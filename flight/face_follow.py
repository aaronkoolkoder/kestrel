#!/usr/bin/env python3
"""Follow a face with the drone (Pi 4 + camera -> Pixhawk over MAVLink), and spray it with --fire.

SAFETY DESIGN
  * This script NEVER arms, takes off, or takes control.
  * The pilot takes off normally, then flips the RC mode switch to
      ArduPilot: GUIDED      PX4: OFFBOARD
    Only in that mode does the autopilot obey these commands. Flip back to
    Loiter/Position (or your usual mode) at any time to take control back instantly.
  * Commands are velocity requests (default max 1.5 m/s forward, 45 deg/s yaw).
    It holds its height, or with --height face stays --above m above the face (--min-alt to
    --max-alt above take-off). The pilot's throttle changes the height either way.
    PX4: the tilt or turn stick also takes control back (flight/vehicle.py).
  * Keeps --distance metres from the face (worked out from the face's size in the image),
    flying forward faster the further behind it is. Turns by compass heading (aim.HeadingTracker).
  * Face missed for a frame or two -> carries on for 0.3 s; lost longer -> hover
    (still turning the way they went for --search s).
  * FLY AT ABOUT 2 m. With the camera level, from 3 m up a standing person's face is only
    in frame from ~1.9 m away, and faces are too small to detect beyond ~4-5 m.
  * The pump NEVER fires unless --fire is given. The rules are turret.py's: the drone must be
    ARMED and in OFFBOARD, and the face centred and within --max-range for half a second. At
    most 10 s at a time and --max-spray s in all. The pump goes off when they aren't, when the
    pilot takes over, if this script hangs, and on exit, Ctrl+C or crash.
  * Only follow and spray people who agreed to it.
  * Camera stops giving frames (3 s) -> pump off, sends hover, exits. PX4 then leaves Offboard
    (its Offboard-loss failsafe), instead of the script hanging mid-command.

USAGE (on the Pi)
  python3 flight/face_follow.py --dry-run                        # no Pixhawk: prints commands, video at :8000
  python3 flight/face_follow.py --device /dev/ttyACM0            # Pixhawk on USB (bench test, PROPS OFF)
  python3 flight/face_follow.py --device /dev/ttyAMA0 --baud 921600 --target Aaron          # TELEM2 wiring
  python3 flight/face_follow.py --dry-run --fire --fake-pump     # see when it WOULD spray
  --target NAME  follow only this enrolled person (python3 vision/faces.py enroll NAME); default: biggest face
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
import faces
import mjpeg
from camera import Camera, CameraStalled
from detectors import FaceFinder
from snapshots import Snapshots
from vehicle import Vehicle

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--device", default="/dev/ttyACM0")
ap.add_argument("--baud", type=int, default=921600)
ap.add_argument("--dry-run", action="store_true", help="no Pixhawk; just print commands")
ap.add_argument("--target", help="enrolled name to follow (default: biggest face)")
ap.add_argument("--flip", action="store_true", help="camera mounted upside down")
ap.add_argument("--port", type=int, default=8000, help="video page port (0 = off)")
ap.add_argument("--distance", type=float, default=2.0, help="metres to keep from the face")
ap.add_argument("--fwd-gain", type=float, default=1.0,
                help="m/s forward per metre too far (1: 1 m/s when 1 m further than --distance)")
ap.add_argument("--fwd-i", type=float, default=0.0,
                help="m/s more per metre-second too far: builds up while they keep walking away, so it "
                     "doesn't trail behind (0 = off; cleared when closer than --distance or the face is lost)")
ap.add_argument("--fwd-d", type=float, default=0.0,
                help="m/s per m/s the gap changes: brakes while it closes, e.g. when they stop (0 = off)")
ap.add_argument("--max-fwd", type=float, default=1.5, help="max forward speed m/s (walking pace is 1.2-1.4)")
ap.add_argument("--max-back", type=float, default=0.5, help="max backward speed m/s")
ap.add_argument("--max-yaw", type=float, default=45.0, help="max yaw rate deg/s")
ap.add_argument("--yaw-gain", type=float, default=1.5,
                help="deg/s of turn per degree the face is off (1.5: full 45 deg/s from 30 deg off)")
ap.add_argument("--search", type=float, default=1.5,
                help="face lost: keep turning the way it went for this many seconds")
ap.add_argument("--hfov", type=float, default=aim.HFOV_DEG, help="camera horizontal field of view, deg")
ap.add_argument("--rate", type=float, default=15.0,
                help="max frames per second (a Pi 4 on 32-bit Pi OS manages ~15)")
ap.add_argument("--height", choices=["hold", "face"], default="hold",
                help="hold: keep the height it started at. face: stay --above m above the face")
ap.add_argument("--above", type=float, default=0.5, help="--height face: metres above the face")
ap.add_argument("--min-alt", type=float, default=1.5, help="--height face: never lower by itself, m above take-off")
ap.add_argument("--max-alt", type=float, default=3.0, help="--height face: never higher by itself, m above take-off")
ap.add_argument("--tilt", type=float, default=11.0, help="degrees the camera points down (--height face)")
ap.add_argument("--max-vz", type=float, default=0.3, help="fastest it changes height by itself, m/s")
ap.add_argument("--thresh", type=float, default=0.6, help="face detector confidence")
ap.add_argument("--no-window", action="store_true",
                help="only search the shrunk whole frame, no full-resolution sections (halves the range)")
ap.add_argument("--ev", type=float, default=1.0,
                help="Pi camera exposure compensation in stops (+1 = twice as bright: faces against a bright sky)")
ap.add_argument("--exposure", choices=["fast", "normal", "short"], default="fast",
                help="Pi camera: 'fast' holds about 2 ms so motor vibration doesn't smear the picture (grainier)")
ap.add_argument("--hold", type=float, default=0.7,
                help="seconds a lost face is still looked for where it was before giving up")
ap.add_argument("--relock", type=float, default=2.0,
                help="seconds after that in which a face near the same spot is taken back at once")
ap.add_argument("--min-range", type=float, default=0.5,
                help="ignore faces nearer than this many metres, they're false ones (0 = off)")
ap.add_argument("--aim-x", type=float, default=0.0, help="crosshair shift left/right (-1..1), from spray tests")
ap.add_argument("--aim-y", type=float, default=0.0, help="crosshair shift up/down (-1..1), drawn only")
ap.add_argument("--fire", action="store_true", help="allow the pump to fire at all")
ap.add_argument("--fake-pump", action="store_true", help="print instead of switching GPIO")
ap.add_argument("--pin", type=int, default=18, help="pump MOSFET gate, BCM numbering (18 = pin 12)")
ap.add_argument("--tolerance", type=float, default=0.05, help="spray when the face is within +-this offset of the crosshair")
ap.add_argument("--max-range", type=float, default=3.0, help="spray only at faces at most this many metres away")
ap.add_argument("--max-spray", type=float, default=30.0, help="seconds of spraying per run (about one 150 ml tank)")
ap.add_argument("--snapshots", help="while in control (or in --dry-run), save the annotated picture to this folder "
                                    "once a second and whenever the face is lost; one subfolder per run")
ap.add_argument("--snapshot-limit", type=int, default=3000, help="delete the oldest runs beyond this many pictures")
a = ap.parse_args()
if not 1 <= a.rate <= 30:
    raise SystemExit("--rate must be 1-30 frames per second.")
if not 0.2 <= a.yaw_gain <= 5:
    raise SystemExit("--yaw-gain is now deg/s per degree off target: use 0.2-5 (default 1.5).")
if a.distance < 1.0:
    raise SystemExit("--distance under 1 m is too close to a person.")
if a.min_range >= a.distance:
    raise SystemExit("--min-range must be smaller than --distance.")

W, H, DW, DH = 640, 480, 320, 240
RATE_HZ = a.rate
CAMERA_DELAY = 0.05                  # s: a frame is about this old when read() returns it
COAST = 0.3                          # s: keep the last forward speed through a missed detection

DEADBAND_YAW, DEADBAND_DIST = 1.0, 0.15


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# systemd stops this with SIGTERM: clean up as for Ctrl+C, so the pump can't be left running
signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))

vehicle = None if a.dry_run else Vehicle(a.device, a.baud)

pump = None
if a.fire:
    from pump import Pump
    pump = Pump(a.pin, fake=a.fake_pump, log=lambda s: print(time.strftime("%H:%M:%S"), s, flush=True))
rule = aim.FireRule(a.tolerance, max(1, round(a.rate / 2)), max_total=a.max_spray)
AX, AY = int(W / 2 * (1 + a.aim_x)), int(H / 2 * (1 + a.aim_y))      # crosshair, pixels
TOL = int(a.tolerance * W / 2)

# ---------------- Vision ----------------
detector, recognizer = faces.load_models()
detector.setScoreThreshold(a.thresh)
finder = FaceFinder(detector, (DW, DH), window=not a.no_window, confirm=3, new_score=0.8,
                    max_width=aim.face_frac(a.min_range, a.hfov) if a.min_range > 0 else None,
                    miss_limit=max(1, round(a.hold * a.rate)), relock_frames=round(a.relock * a.rate))
db = faces.load_db()
if a.target and a.target not in db:
    raise SystemExit(f"'{a.target}' is not enrolled. Enrolled: {', '.join(db) or 'nobody'}")

cam = Camera(W, H, flip=a.flip, ev=a.ev, short=a.exposure == "short",
             fast=a.exposure == "fast")
print(f"Camera: {cam.kind}", flush=True)
if a.port:
    mjpeg.start(a.port)
    print(f"Video: http://raspberrypi.local:{a.port}", flush=True)


def pick_target(frame, dets):
    """Return (box, label) of the face to follow, or (None, None)."""
    best, best_label, best_key = None, None, -1
    for d in dets:
        box = d.copy()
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


keeper = aim.HeightKeeper(a.height == "face", a.above, a.min_alt, a.max_alt, a.max_vz)
tracker = aim.HeadingTracker(a.yaw_gain, a.max_yaw, DEADBAND_YAW, a.search)
spacer = aim.DistanceKeeper(a.fwd_gain, a.fwd_i, a.max_fwd, a.max_back, DEADBAND_DIST, a.fwd_d)
snaps = Snapshots(a.snapshots, a.snapshot_limit, "_follow") if a.snapshots else None
print("Running. Ctrl+C to stop.", flush=True)
last_print = 0
last_seen = 0
dist = None            # smoothed distance to the face, m
vx_last = 0.0
t_gap = None           # when the last gap went to `spacer`
stalled = False        # camera stopped giving frames -> hover and exit instead of hanging
try:
    while True:
        t0 = time.time()
        try:
            frame = cam.read()
        except CameraStalled as e:
            print(f"CAMERA STALLED: {e}. Sending hover and exiting.", flush=True)
            stalled = True
            break
        if frame is None:
            print("End of video.", flush=True)
            break
        t_frame = time.time() - CAMERA_DELAY
        heading_at_frame = vehicle.heading_deg(t_frame) if vehicle else 0.0
        box, label = pick_target(frame, finder.find(frame))   # frame pixels
        finder.focus(box)                                       # look closer at this face next frame

        vx = vz = 0.0
        bearing = err = face_up = None
        if box is not None:
            last_seen = time.time()
            x, y, w, h = box[:4]
            ex = ((x + w / 2) - W / 2) / (W / 2)          # -1 (left) .. +1 (right)
            ey = ((y + h / 2) - H / 2) / (H / 2)          # -1 (top)  .. +1 (bottom)
            err = aim.offset(x + w / 2, W, a.aim_x)       # the same, from the crosshair
            bearing = aim.bearing_deg(err, a.hfov)
            d = aim.face_distance(w / W, a.hfov)
            dist = d if dist is None else dist + 0.4 * (d - dist)
            gap = dist - a.distance                       # + = too far, - = too close
            vx = spacer.update(gap, abs(bearing) < 15,    # only move fwd/back when roughly facing them
                               0.0 if t_gap is None else t_frame - t_gap)
            t_gap = t_frame
            if vehicle and y > 1 and y + h < H - 1:       # not cut off by the top or bottom edge
                face_up = aim.face_height(dist, ex, ey, a.tilt, *vehicle.tilt_deg(t_frame), a.hfov, H / W)
            cx, cy = int(x + w / 2), int(y + h / 2)
            cv2.line(frame, (AX, AY), (cx, cy), (0, 255, 255), 2)
            label = f"{label} {dist:.1f} m"
        elif time.time() - last_seen < COAST:
            vx = vx_last                                  # one missed detection: don't brake
        else:
            dist = t_gap = None
            spacer.reset()
        vx_last = vx
        now = time.time()
        yaw = math.radians(tracker.update(bearing, heading_at_frame,
                                          vehicle.heading_deg() if vehicle else 0.0, t_frame, now))

        # --- supervisor: may the pump fire? ---
        in_ctrl = vehicle.in_control() if vehicle else False
        if vehicle and not in_ctrl:
            spacer.reset()           # the pilot is flying: don't build up speed for the handover
        allowed = a.fire and (not vehicle or in_ctrl and vehicle.armed and not vehicle.pilot_flying())
        if rule.update(err, 0.0, allowed, dist is not None and dist <= a.max_range):
            pump.spray(0.3)              # keeps it on; goes off by itself if this loop hangs
        elif pump:
            pump.stop()

        if vehicle:
            vz = keeper.update(*vehicle.heights(), vehicle.climb_rate(), face_up, now)
            vehicle.send_velocity(vx, 0.0, vz, yaw)
            status = f"{vehicle.mode}{' ARMED' if vehicle.armed else ''}" + \
                     (" [FOLLOWING]" if in_ctrl else f" (switch to {vehicle.follow_mode} to follow)")
        else:
            status = "DRY RUN"
        if a.fire:
            status += f"  {rule.status()}"
            color = (0, 0, 255) if pump.busy() else (255, 255, 255)
            cv2.drawMarker(frame, (AX, AY), color, cv2.MARKER_CROSS, 30, 2)
            for lx in (AX - TOL, AX + TOL):
                cv2.line(frame, (lx, 0), (lx, H), (80, 80, 80), 1)
            if pump.busy():
                cv2.putText(frame, "FIRE", (W - 90, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)

        cmd = f"fwd {vx:+.2f} m/s  yaw {math.degrees(yaw):+.0f} deg/s  down {vz:+.2f}"
        cv2.putText(frame, status, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.putText(frame, cmd if box is not None or yaw else "no target -> hover",
                    (8, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        if snaps and (in_ctrl or not vehicle):
            snaps.update(frame, box is not None, now)
        if a.port:
            mjpeg.publish(frame)
        if time.time() - last_print > 0.5:
            print(f"{status:<40} {label or 'no target':<16} {cmd}", flush=True)
            last_print = time.time()

        time.sleep(max(0.0, 1 / RATE_HZ - (time.time() - t0)))
except KeyboardInterrupt:
    pass
finally:
    if pump:
        pump.close()
    if vehicle:
        for _ in range(5):
            vehicle.send_velocity(0, 0, 0, 0)
            time.sleep(0.05)
    cam.close()
    print(f"Stopped: pump off, sent hover. Sprayed: {rule.total:.1f} s", flush=True)
    if stalled:
        os._exit(3)    # Picamera2's threads can keep a stalled process alive
