#!/usr/bin/env python3
"""Turret mode: hover in place, turn to face a person, squirt water when they're centred.

SAFETY DESIGN
  * This script NEVER arms, takes off, or takes control.
  * The pilot takes off in Position mode, then flips the RC mode switch to OFFBOARD.
    Only then does PX4 obey: it holds the spot where Offboard started and only turns (yaw).
    Flip back to Position (or push the tilt or turn stick) to take control back instantly.
    The throttle only changes the height, once it has been in the middle (flight/vehicle.py).
  * Aims by compass heading (aim.HeadingTracker): it knows which way the drone pointed when
    each frame was taken, so camera delay doesn't make it overshoot, and it matches a walking
    person's speed round the drone. Person lost -> keeps turning their way for --search s,
    then holds still.
  * Camera stops giving frames (3 s) -> pump off, hold sent, exit; turret.service restarts it.
  * The pump NEVER fires unless --fire is given. With a Pixhawk connected it also needs
    the drone ARMED and in OFFBOARD. It sprays without a break while the person stays
    centred, at most 10 s at a time and --max-spray s in all. The pump goes off when they
    aren't, when the pilot takes over, if this script hangs, and on exit, Ctrl+C or crash.
  * Only aim at people who agreed to be sprayed.

USAGE (on the Pi)
  python3 flight/turret.py --dry-run                             # no Pixhawk, no pump: watch :8000
  python3 flight/turret.py --dry-run --fire --fake-pump          # see when it WOULD fire
  python3 flight/turret.py --dry-run --fire                      # bench: real pump/LED on GPIO18, no drone
  python3 flight/turret.py --device /dev/ttyAMA0                 # TELEM2, props OFF: check yaw commands
  python3 flight/turret.py --device /dev/ttyAMA0 --fire          # flight (after the tests above)
Simulator (PX4 SITL on the same computer, video file instead of the camera):
  python3 flight/turret.py --device udpin:0.0.0.0:14540 --source clip.mp4 --fire --fake-pump
"""
import argparse
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

import cv2

import aim
import mjpeg
from camera import Camera, CameraStalled
from detectors import FaceDetector, PersonDetector

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
g = ap.add_argument_group("connection")
g.add_argument("--device", default="/dev/ttyAMA0", help="/dev/ttyAMA0 (TELEM2 on pins 8/10), /dev/ttyACM0 (USB), udpin:... (SITL)")
g.add_argument("--baud", type=int, default=921600, help="must match SER_TEL2_BAUD")
g.add_argument("--dry-run", action="store_true", help="no Pixhawk; just print commands")
g = ap.add_argument_group("camera / detection")
g.add_argument("--detect", choices=["person", "face"], default="person")
g.add_argument("--model", help="YOLO model (default: yolo11n_ncnn_model/ if present, else yolo11n.pt)")
g.add_argument("--target", help="face mode only: aim only at this enrolled person")
g.add_argument("--source", help="video file or USB camera index instead of the Pi camera")
g.add_argument("--flip", action="store_true", help="camera mounted upside down")
g.add_argument("--no-window", action="store_true",
               help="face mode: only search the shrunk whole frame, no full-resolution sections (halves the range)")
g.add_argument("--min-range", type=float, default=0.5,
               help="face mode: ignore faces nearer than this many metres, they're false ones (0 = off)")
g.add_argument("--width", type=int, default=640)
g.add_argument("--height", type=int, default=480, help="use 360 with Camera Module 3 Wide to keep the full 120 deg")
g.add_argument("--port", type=int, default=8000, help="video page port (0 = off)")
g.add_argument("--rate", type=float, default=10.0,
               help="max frames per second (a Pi 4 on 32-bit Pi OS manages ~15 in face mode)")
g.add_argument("--ev", type=float, default=1.0,
               help="Pi camera exposure compensation in stops (+1 = twice as bright: faces against a bright sky)")
g.add_argument("--exposure", choices=["fast", "normal", "short"], default="fast",
               help="Pi camera: 'fast' holds about 2 ms so motor vibration doesn't smear the picture (grainier)")
g.add_argument("--hold", type=float, default=0.7,
               help="face mode: seconds a lost face is still looked for where it was before giving up")
g.add_argument("--relock", type=float, default=2.0,
               help="face mode: seconds after that in which a face near the same spot is taken back at once")
g = ap.add_argument_group("aiming")
g.add_argument("--yaw-gain", type=float, default=1.5,
               help="deg/s of turn per degree the target is off (1.5: full 45 deg/s from 30 deg off)")
g.add_argument("--max-yaw", type=float, default=45.0, help="max yaw rate deg/s")
g.add_argument("--deadband", type=float, default=0.5, help="no turning when within this many degrees")
g.add_argument("--search", type=float, default=1.5,
               help="target lost: keep turning the way it was going for this many seconds")
g.add_argument("--hfov", type=float, default=aim.HFOV_DEG,
               help="camera horizontal field of view, deg (our wide OV5647: 90, normal Pi Camera v1: 53.5, Module 3 Wide: 102)")
g.add_argument("--switch-ratio", type=float, default=1.3,
               help="switch to another person only if their box is this many times bigger (nearer)")
g.add_argument("--aim-x", type=float, default=0.0, help="crosshair shift left/right (-1..1), from spray tests")
g.add_argument("--aim-y", type=float, default=0.0, help="crosshair shift up/down (-1..1), drawn only")
g = ap.add_argument_group("water")
g.add_argument("--fire", action="store_true", help="allow the pump to fire at all")
g.add_argument("--fake-pump", action="store_true", help="print instead of switching GPIO")
g.add_argument("--pin", type=int, default=18, help="pump MOSFET gate, BCM numbering (18 = pin 12)")
g.add_argument("--lock-frames", type=int,
               help="frames in a row on target before firing (default: half a second's worth at --rate)")
g.add_argument("--tolerance", type=float, default=0.05, help="'centred' = within +-this offset")
g.add_argument("--min-height", type=float, default=0.0,
               help="fire only if the person's box is at least this fraction of image height (range limit)")
g.add_argument("--max-range", type=float, default=5.0,
               help="face mode: fire only at faces estimated at most this many metres away (0 = no limit)")
g.add_argument("--max-spray", type=float, default=30.0, help="seconds of spraying per run (about one 150 ml tank)")
g = ap.add_argument_group("testing")
g.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = run forever)")
g.add_argument("--save", help="also write the annotated video to this .mp4 file")
g.add_argument("--snapshots", help="while in control (or in --dry-run), save the annotated picture to this folder "
                                   "once a second and whenever the target is lost; one subfolder per run")
g.add_argument("--snapshot-limit", type=int, default=3000, help="delete the oldest runs beyond this many pictures")
a = ap.parse_args()
if not 1 <= a.rate <= 30:
    raise SystemExit("--rate must be 1-30 frames per second.")
if not 0.2 <= a.yaw_gain <= 5:
    raise SystemExit("--yaw-gain is now deg/s per degree off target: use 0.2-5 (default 1.5).")
if a.lock_frames is None:
    a.lock_frames = max(1, round(a.rate / 2))   # on target for ~0.5 s before firing, at any --rate

RATE_HZ = a.rate
CAMERA_DELAY = 0.05    # s: a frame is about this old when read() returns it
signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))

# ---------------- Set up ----------------
vehicle = None
if not a.dry_run:
    from vehicle import Vehicle
    vehicle = Vehicle(a.device, a.baud)

pump = None
if a.fire:
    from pump import Pump
    pump = Pump(a.pin, fake=a.fake_pump, log=lambda s: print(time.strftime("%H:%M:%S"), s, flush=True))

detector = PersonDetector(a.model) if a.detect == "person" else FaceDetector(
    target=a.target, window=not a.no_window,
    max_width=aim.face_frac(a.min_range, a.hfov) if a.min_range > 0 else None,
    miss_limit=max(1, round(a.hold * a.rate)), relock_frames=round(a.relock * a.rate))
cam = Camera(a.width, a.height, flip=a.flip, source=a.source, ev=a.ev, short=a.exposure == "short",
             fast=a.exposure == "fast")
print(f"Camera: {cam.kind}", flush=True)
rule = aim.FireRule(a.tolerance, a.lock_frames, a.min_height, max_total=a.max_spray)
tracker = aim.HeadingTracker(a.yaw_gain, a.max_yaw, a.deadband, a.search)
writer = None
if a.port:
    mjpeg.start(a.port)
    print(f"Video: http://raspberrypi.local:{a.port}", flush=True)


def draw(frame, tgt, err, yaw_deg, status, firing):
    H, W = frame.shape[:2]
    ax, ay = int(W / 2 * (1 + a.aim_x)), int(H / 2 * (1 + a.aim_y))
    tol = int(a.tolerance * W / 2)
    cv2.line(frame, (ax - tol, 0), (ax - tol, H), (80, 80, 80), 1)
    cv2.line(frame, (ax + tol, 0), (ax + tol, H), (80, 80, 80), 1)
    cv2.drawMarker(frame, (ax, ay), (0, 0, 255) if firing else (255, 255, 255), cv2.MARKER_CROSS, 30, 2)
    if tgt is not None:
        x, y, w, h, _, label = tgt
        color = (0, 255, 0) if abs(err) <= a.tolerance else (0, 200, 255)
        cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)), color, 2)
        cv2.putText(frame, label, (int(x), max(15, int(y) - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        cv2.line(frame, (ax, ay), (int(x + w / 2), ay), (0, 255, 255), 2)
    cv2.putText(frame, status, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    bottom = (f"yaw {yaw_deg:+.0f} deg/s  offset {err:+.2f}" if tgt is not None
              else f"searching: yaw {yaw_deg:+.0f} deg/s" if yaw_deg else "no target -> hold")
    cv2.putText(frame, bottom, (8, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
    if firing:
        cv2.putText(frame, "FIRE", (W - 90, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)


class Snapshots:
    """Annotated pictures on the SD card, to see afterwards why a target was lost.
    Files: <folder>/run_NNN/NNNNN_seen.jpg or _lost.jpg (the Pi's clock is unreliable, so numbered)."""

    def __init__(self, folder, limit):
        self.folder, self.limit = folder, limit
        self.dir, self.n, self.last, self.seen = None, 0, 0.0, False

    def _start(self):
        os.makedirs(self.folder, exist_ok=True)
        runs = sorted(d for d in os.listdir(self.folder) if d.startswith("run_"))
        nxt = int(runs[-1][4:]) + 1 if runs else 1
        total = sum(len(os.listdir(os.path.join(self.folder, d))) for d in runs)
        while runs and total > self.limit:                 # free space: oldest runs first
            old = os.path.join(self.folder, runs.pop(0))
            total -= len(os.listdir(old))
            for f in os.listdir(old):
                os.remove(os.path.join(old, f))
            os.rmdir(old)
        self.dir = os.path.join(self.folder, f"run_{nxt:03d}")
        os.makedirs(self.dir)
        print(f"Snapshots: {self.dir}", flush=True)

    def update(self, frame, seen, now):
        lost_now = self.seen and not seen
        self.seen = seen
        if now - self.last < (0.3 if lost_now else 1.0):
            return
        try:
            if self.dir is None:
                self._start()
            self.n += 1
            cv2.imwrite(os.path.join(self.dir, f"{self.n:05d}_{'seen' if seen else 'lost'}.jpg"), frame,
                        [cv2.IMWRITE_JPEG_QUALITY, 70])
            self.last = now
        except OSError as e:
            print(f"Snapshot not saved: {e}", flush=True)
            self.last = now


snaps = Snapshots(a.snapshots, a.snapshot_limit) if a.snapshots else None

# ---------------- Main loop ----------------
print("Running. Ctrl+C to stop.", flush=True)
hold = None            # (north, east, down) latched when Offboard starts; the throttle moves `down`
t_hold = time.time()
tgt = None             # person being tracked (kept until someone is clearly nearer)
frames, last_print, fps, t_prev = 0, 0.0, 0.0, time.time()
stalled = False        # camera stopped giving frames -> exit, so turret.service restarts us
try:
    while True:
        t0 = time.time()
        try:
            frame = cam.read()
        except CameraStalled as e:
            print(f"CAMERA STALLED: {e}. Exiting so the service restarts with a fresh camera.", flush=True)
            stalled = True
            break
        if frame is None:
            print("End of video.", flush=True)
            break
        t_frame = time.time() - CAMERA_DELAY
        heading_at_frame = vehicle.heading_deg(t_frame) if vehicle else 0.0
        H, W = frame.shape[:2]
        tgt = aim.pick_target(detector.detect(frame), tgt, a.switch_ratio)
        if hasattr(detector, "focus"):
            detector.focus(tgt)        # look closer at this face next frame

        err = None
        if tgt is not None:
            x, y, w, h = tgt[:4]
            err = aim.offset(x + w / 2, W, a.aim_x)
        now = time.time()
        yaw_deg = tracker.update(None if err is None else aim.bearing_deg(err, a.hfov), heading_at_frame,
                                 vehicle.heading_deg() if vehicle else 0.0, t_frame, now)

        # --- supervisor: may the pump fire? ---
        if vehicle:
            in_ctrl = vehicle.in_control()
            allowed = a.fire and in_ctrl and vehicle.armed and not vehicle.pilot_flying()
        else:
            in_ctrl = False
            allowed = a.fire
        h_frac = tgt[3] / H if tgt is not None else 0.0
        dist = aim.face_distance(tgt[2] / W, a.hfov) if tgt is not None and a.detect == "face" else None
        in_range = not a.max_range or dist is None or dist <= a.max_range
        if rule.update(err, h_frac, allowed, in_range):
            pump.spray(0.3)              # keeps it on; goes off by itself if this loop hangs
        elif pump:
            pump.stop()
        firing = bool(pump and pump.busy())

        # --- send to PX4 (always streaming, so Offboard can be switched on) ---
        if vehicle:
            yaw_rad = math.radians(yaw_deg)
            if in_ctrl:
                if hold is None and vehicle.has_position():
                    hold = vehicle.position
                    print(f"OFFBOARD: holding N {hold[0]:.1f} E {hold[1]:.1f} D {hold[2]:.1f}", flush=True)
            else:
                hold = None
            vz, dt, t_hold = vehicle.climb_rate(), min(0.2, time.time() - t_hold), time.time()
            if hold is not None:
                if vz and vehicle.has_position():
                    z = vehicle.position[2]             # stay near the drone, so it stops when the stick does
                    hold = (*hold[:2], max(z - 0.5, min(z + 0.5, hold[2] + vz * dt)))
                vehicle.send_hold_and_yaw(*hold, yaw_rad, vz)
            elif vehicle.has_position():
                vehicle.send_hold_and_yaw(*vehicle.position, 0.0)   # ready: hold here when switched
            else:
                vehicle.send_velocity(0.0, 0.0, 0.0, yaw_rad if in_ctrl else 0.0)
            status = f"{vehicle.mode}{' ARMED' if vehicle.armed else ''}" + \
                     (" [TURRET]" if in_ctrl else f" (switch to {vehicle.follow_mode})")
        else:
            status = "DRY RUN"
        status += f"  {rule.status()}" + ("" if a.fire else "  (pump off: no --fire)")

        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3)
        t_prev = now
        if dist is not None:
            status += f"  {dist:.1f} m" + ("" if in_range else " (too far)")
        draw(frame, tgt, err or 0.0, yaw_deg, status, firing)
        if snaps and (in_ctrl or not vehicle):
            snaps.update(frame, tgt is not None, now)
        if a.port:
            mjpeg.publish(frame)
        if a.save:
            if writer is None:
                writer = cv2.VideoWriter(a.save, cv2.VideoWriter_fourcc(*"mp4v"), RATE_HZ, (W, H))
            writer.write(frame)
        if now - last_print > 0.5:
            who = tgt[5] if tgt is not None else "no target"
            print(f"{fps:4.1f} fps  {status:<58} {who:<14} yaw {yaw_deg:+5.1f} deg/s", flush=True)
            last_print = now

        frames += 1
        if a.max_frames and frames >= a.max_frames:
            break
        time.sleep(max(0.0, 1 / RATE_HZ - (time.time() - t0)))
except KeyboardInterrupt:
    pass
finally:
    if pump:
        pump.close()
    if vehicle:
        for _ in range(5):
            if hold is not None:
                vehicle.send_hold_and_yaw(*hold, 0.0)
            else:
                vehicle.send_velocity(0, 0, 0, 0)
            time.sleep(0.05)
    cam.close()
    if writer:
        writer.release()
    print(f"Stopped: pump off, sent hold. Sprayed: {rule.total:.1f} s", flush=True)
    if stalled:
        os._exit(3)    # Picamera2's threads can keep a stalled process alive; systemd restarts it in 5 s
