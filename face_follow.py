#!/usr/bin/env python3
"""Follow a face with the drone (Pi 4 + camera -> Pixhawk over MAVLink).

SAFETY DESIGN
  * This script NEVER arms, takes off, or changes flight mode.
  * The pilot takes off normally, then flips the RC mode switch to
      ArduPilot: GUIDED      PX4: OFFBOARD
    Only in that mode does the autopilot obey these commands. Flip back to
    Loiter/Position (or your usual mode) at any time to take control back instantly.
  * Commands are slow velocity requests (default max 1 m/s forward, 30 deg/s yaw).
    It holds altitude unless --use-vertical is given.
  * No target in view -> commands zero velocity (hover).

USAGE (on the Pi)
  python3 face_follow.py --dry-run --flip                 # no Pixhawk: prints commands, video at :8000
  python3 face_follow.py --device /dev/ttyACM0 --flip     # Pixhawk on USB (bench test, PROPS OFF)
  python3 face_follow.py --device /dev/ttyAMA0 --baud 921600 --flip --target Aaron   # TELEM2 wiring
  --target NAME  follow only this enrolled person (python3 faces.py enroll NAME); default: biggest face
"""
import argparse
import math
import threading
import time

import cv2
from libcamera import Transform
from picamera2 import Picamera2

import faces
import mjpeg

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--device", default="/dev/ttyACM0")
ap.add_argument("--baud", type=int, default=921600)
ap.add_argument("--dry-run", action="store_true", help="no Pixhawk; just print commands")
ap.add_argument("--target", help="enrolled name to follow (default: biggest face)")
ap.add_argument("--flip", action="store_true", help="camera mounted upside down")
ap.add_argument("--port", type=int, default=8000, help="video page port (0 = off)")
ap.add_argument("--face-size", type=float, default=0.12,
                help="desired face width as fraction of image (bigger = follows closer)")
ap.add_argument("--max-fwd", type=float, default=1.0, help="max forward speed m/s")
ap.add_argument("--max-back", type=float, default=0.5, help="max backward speed m/s")
ap.add_argument("--max-yaw", type=float, default=30.0, help="max yaw rate deg/s")
ap.add_argument("--use-vertical", action="store_true", help="also climb/descend to center the face")
ap.add_argument("--max-vz", type=float, default=0.3)
ap.add_argument("--thresh", type=float, default=0.6, help="face detector confidence")
a = ap.parse_args()

W, H, DW, DH = 640, 480, 320, 240
SX, SY = W / DW, H / DH
RATE_HZ = 10

# Gains (start gentle; tune in flight)
K_YAW = math.radians(a.max_yaw)      # full yaw rate when face is at image edge
K_FWD = 8.0                          # m/s per unit of face-size error
K_VZ = a.max_vz
DEADBAND_X, DEADBAND_SIZE, DEADBAND_Y = 0.08, 0.015, 0.15


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ---------------- MAVLink ----------------
class Vehicle:
    def __init__(self, device, baud):
        from pymavlink import mavutil
        self.mavutil = mavutil
        print(f"Connecting to Pixhawk on {device} @ {baud} ...", flush=True)
        self.m = mavutil.mavlink_connection(device, baud=baud, source_system=1, source_component=191)
        hb = self.m.wait_heartbeat(timeout=10)
        if hb is None:
            raise SystemExit("No heartbeat from Pixhawk - check wiring/baud/params.")
        self.px4 = hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4
        print(f"Connected: {'PX4' if self.px4 else 'ArduPilot'} (system {self.m.target_system})", flush=True)
        self.mode, self.armed = "?", False
        self.follow_mode = "OFFBOARD" if self.px4 else "GUIDED"
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        last_hb = 0
        while True:
            if time.time() - last_hb > 1:  # companion heartbeat
                self.m.mav.heartbeat_send(self.mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                          self.mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = time.time()
            msg = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg and msg.get_srcSystem() == self.m.target_system and msg.type != 6:
                self.mode = self.m.flightmode
                self.armed = bool(msg.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def in_control(self):
        return self.follow_mode in str(self.mode).upper()

    def send_velocity(self, vx, vy, vz, yaw_rate):
        # body frame: x forward, y right, z down; ignore position/accel/yaw, use velocity + yaw_rate
        mask = 0b0000_0101_1100_0111
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            self.mavutil.mavlink.MAV_FRAME_BODY_NED, mask,
            0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)


vehicle = None if a.dry_run else Vehicle(a.device, a.baud)

# ---------------- Vision ----------------
detector, recognizer = faces.load_models()
detector.setScoreThreshold(a.thresh)
detector.setInputSize((DW, DH))
db = faces.load_db()
if a.target and a.target not in db:
    raise SystemExit(f"'{a.target}' is not enrolled. Enrolled: {', '.join(db) or 'nobody'}")

picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(
    main={"size": (W, H), "format": "RGB888"}, transform=Transform(hflip=a.flip, vflip=a.flip)))
picam2.start()
if a.port:
    mjpeg.start(a.port)
    print(f"Video: http://raspberrypi.local:{a.port}", flush=True)


def pick_target(frame, dets):
    """Return (box, label) of the face to follow, or (None, None)."""
    best, best_label, best_key = None, None, -1
    for d in dets:
        box = d.copy()
        box[0:14:2] *= SX
        box[1:14:2] *= SY
        label, color = f"face {d[-1]:.2f}", (255, 200, 0)
        key = box[2] * box[3]  # area
        if db:
            who, score = faces.identify(db, faces.embed(recognizer, frame, box))
            label = f"{who} {score:.2f}"
            color = (0, 200, 0) if who != "Unknown" else (0, 0, 255)
            if a.target:
                key = score if who == a.target else -1
        faces.draw(frame, box, label, color)
        if key > best_key:
            best, best_label, best_key = box, label, key
    return best, best_label


print("Running. Ctrl+C to stop.", flush=True)
last_print = 0
last_seen = 0
try:
    while True:
        t0 = time.time()
        frame = picam2.capture_array()
        _, dets = detector.detect(cv2.resize(frame, (DW, DH)))
        box, label = pick_target(frame, [] if dets is None else dets)

        vx = vz = yaw = 0.0
        if box is not None:
            last_seen = time.time()
            x, y, w, h = box[:4]
            ex = ((x + w / 2) - W / 2) / (W / 2)          # -1 (left) .. +1 (right)
            ey = ((y + h / 2) - H / 2) / (H / 2)          # -1 (top)  .. +1 (bottom)
            size_err = a.face_size - w / W                # + = too far, - = too close
            if abs(ex) > DEADBAND_X:
                yaw = clamp(K_YAW * ex, -K_YAW, K_YAW)
            if abs(size_err) > DEADBAND_SIZE and abs(ex) < 0.5:   # only move fwd/back when roughly centered
                vx = clamp(K_FWD * size_err, -a.max_back, a.max_fwd)
            if a.use_vertical and abs(ey) > DEADBAND_Y:
                vz = clamp(K_VZ * ey, -a.max_vz, a.max_vz)  # face low in image -> descend (z down +)
            cx, cy = int(x + w / 2), int(y + h / 2)
            cv2.line(frame, (W // 2, H // 2), (cx, cy), (0, 255, 255), 2)

        if vehicle:
            vehicle.send_velocity(vx, 0.0, vz, yaw)
            status = f"{vehicle.mode}{' ARMED' if vehicle.armed else ''}" + \
                     (" [FOLLOWING]" if vehicle.in_control() else f" (switch to {vehicle.follow_mode} to follow)")
        else:
            status = "DRY RUN"

        cmd = f"fwd {vx:+.2f} m/s  yaw {math.degrees(yaw):+.0f} deg/s  down {vz:+.2f}"
        cv2.putText(frame, status, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.putText(frame, cmd if box is not None else "no target -> hover",
                    (8, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        if a.port:
            mjpeg.publish(frame)
        if time.time() - last_print > 0.5:
            print(f"{status:<40} {label or 'no target':<16} {cmd}", flush=True)
            last_print = time.time()

        time.sleep(max(0.0, 1 / RATE_HZ - (time.time() - t0)))
except KeyboardInterrupt:
    pass
finally:
    if vehicle:
        for _ in range(5):
            vehicle.send_velocity(0, 0, 0, 0)
            time.sleep(0.05)
    picam2.stop()
    print("Stopped (sent hover command).")
