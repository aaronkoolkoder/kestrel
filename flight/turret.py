#!/usr/bin/env python3
"""Turret mode: hover in place, turn to face a person, squirt water when they're centred.
With --follow it also flies toward/away from the person to stay in spray range.

SAFETY DESIGN
  * This script NEVER arms, takes off, or changes flight mode.
  * The pilot takes off in Position mode, then flips the RC mode switch to OFFBOARD.
    Only then does PX4 obey: it holds the spot where Offboard started and only turns (yaw).
    Flip back to Position (or move the sticks) to take control back instantly.
  * --follow: mostly just turns. It only flies (forward or back, speed ramped gently) when the
    person is about to leave the comfort band --follow-dist +- --follow-band (default 5 +- 1 m,
    i.e. 4-6 m), then stops again once they're back near --follow-dist. Holds the height it had when
    Offboard started, only moves once roughly facing the person, and never goes more than --leash metres
    (default 15) from where Offboard started. Distance is guessed from box height, so someone
    sitting or crouching looks further away than they are: keep --follow-dist generous.
    While the person's head or feet are cut off by the image edge it backs away at --max-back
    (they're close, and the distance guess is useless then) until the whole person is in view,
    so it settles where they just fit. Mount the camera tilted ~15 deg down (--tilt) and hover
    ~2.5 m: feet then stay in view down to ~3.6 m. With only 5 deg of tilt at 3 m, feet leave
    the view at ~6.5 m and the distance guess gets unreliable well before that. Backing up is blind (the camera faces forward):
    keep the space behind the drone clear.
  * No person in view -> hold still, no turning. With --follow: stop where it is, but keep
    turning the way they went for up to --search-time s (default 2) to find them again after
    they walk past close by; then hold still.
  * The pump NEVER fires unless --fire is given. With a Pixhawk connected it also needs
    the drone ARMED and in OFFBOARD. Bursts are short (0.3 s), with a cooldown and a
    per-run limit. The pump is switched off on exit, Ctrl+C or crash.
  * Only aim at people who agreed to be sprayed.

USAGE (on the Pi)
  python3 flight/turret.py --dry-run --flip                      # no Pixhawk, no pump: watch :8000
  python3 flight/turret.py --dry-run --flip --fire --fake-pump   # see when it WOULD fire
  python3 flight/turret.py --dry-run --flip --fire               # bench: real pump/LED on GPIO18, no drone
  python3 flight/turret.py --device /dev/ttyAMA0 --flip          # TELEM2, props OFF: check yaw commands
  python3 flight/turret.py --device /dev/ttyAMA0 --flip --fire   # flight (after the tests above)
  python3 flight/turret.py --device /dev/ttyAMA0 --flip --follow # follow people (after the tests above)
Simulator on a laptop (PX4 SITL + virtual world, see sim/README.md):
  python3 flight/turret.py --sim walk              # this script, unchanged, in the simulator
  python3 flight/turret.py --sim walk --follow     # any option below works with --sim
"""
import argparse
import math
import os
import signal
import sys
import time

if "--sim" in sys.argv:   # hand over to the laptop simulator, which then runs this file with a virtual camera
    _i = sys.argv.index("--sim")
    _named = _i + 1 < len(sys.argv) and not sys.argv[_i + 1].startswith("-")   # --sim SCENARIO
    _scenario = sys.argv[_i + 1:_i + 2] if _named else []
    _rest = sys.argv[1:_i] + sys.argv[_i + 1 + _named:]
    _run = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim", "run.py")
    os.execv(sys.executable, [sys.executable, _run, *_scenario, *_rest])

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

import cv2

import aim
import mjpeg
from camera import Camera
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
g.add_argument("--width", type=int, default=640)
g.add_argument("--height", type=int, default=480, help="use 360 with Camera Module 3 Wide to keep the full 120 deg")
g.add_argument("--port", type=int, default=8000, help="video page port (0 = off)")
g = ap.add_argument_group("aiming")
g.add_argument("--yaw-gain", type=float, default=40.0, help="deg/s of turn per unit of offset")
g.add_argument("--max-yaw", type=float, default=30.0, help="max yaw rate deg/s")
g.add_argument("--deadband", type=float, default=0.05, help="no turning inside +-this offset")
g.add_argument("--yaw-ff", type=float, default=1.0,
               help="feed-forward: also turn at the rate the person moves around the drone, so it doesn't "
                    "trail someone walking (0 = off; needs the Pixhawk's heading)")
g.add_argument("--lead", type=float, default=0.2,
               help="aim (and fire) where the person will be this many s ahead: camera + YOLO + Pixhawk delay")
g.add_argument("--switch-ratio", type=float, default=1.3,
               help="switch to another person only if their box is this many times bigger (nearer)")
g.add_argument("--aim-x", type=float, default=0.0, help="crosshair shift left/right (-1..1), from spray tests")
g.add_argument("--aim-y", type=float, default=0.0, help="crosshair shift up/down (-1..1), drawn only")
g = ap.add_argument_group("following (--follow)")
g.add_argument("--follow", action="store_true", help="also fly toward/away from the person, not just turn")
g.add_argument("--follow-dist", type=float, default=5.0, help="metres to settle at from the person (inside spray range)")
g.add_argument("--follow-band", type=float, default=1.0,
               help="only fly when the person is further than this from --follow-dist (else just turn), m")
g.add_argument("--accel", type=float, default=1.0, help="max change of follow speed, m/s per second (smoothness)")
g.add_argument("--follow-gain", type=float, default=1.0, help="m/s of speed per metre too far/close")
g.add_argument("--max-speed", type=float, default=1.5, help="max forward speed m/s")
g.add_argument("--max-back", type=float, default=1.2,
               help="max backing-off speed m/s (people walk at ~1-1.4; slower and they walk under the drone)")
g.add_argument("--leash", type=float, default=15.0, help="never go further than this from where Offboard started, m")
g.add_argument("--search-time", type=float, default=2.0,
               help="after losing the person, keep turning the way they went for this long, s (0 = off)")
g.add_argument("--tilt", type=float, default=15.0,
               help="camera tilted down this many deg (mount it ~15 deg down for --follow); used with the "
                    "drone's height to tell where feet leave the image")
g.add_argument("--hfov", type=float, default=54.0,
               help="camera horizontal field of view, deg, for the distance guess (OV5647 54, Camera Module 3 Wide 102)")
g = ap.add_argument_group("water")
g.add_argument("--fire", action="store_true", help="allow the pump to fire at all")
g.add_argument("--fake-pump", action="store_true", help="print instead of switching GPIO")
g.add_argument("--pin", type=int, default=18, help="pump MOSFET gate, BCM numbering (18 = pin 12)")
g.add_argument("--burst", type=float, default=0.3, help="seconds per burst")
g.add_argument("--lock-frames", type=int, default=5, help="frames in a row on target before firing")
g.add_argument("--tolerance", type=float, default=0.05, help="'centred' = within +-this offset")
g.add_argument("--min-height", type=float, default=0.0,
               help="fire only if the person's box is at least this fraction of image height (range limit)")
g.add_argument("--cooldown", type=float, default=1.5, help="seconds between bursts")
g.add_argument("--max-bursts", type=int, default=20, help="bursts per run (tank size)")
g = ap.add_argument_group("testing")
g.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = run forever)")
g.add_argument("--save", help="also write the annotated video to this .mp4 file")
a = ap.parse_args()
if a.burst > 1.0:
    raise SystemExit("--burst over 1 s is not allowed.")

RATE_HZ = 10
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

detector = PersonDetector(a.model) if a.detect == "person" else FaceDetector(target=a.target)
cam = Camera(a.width, a.height, flip=a.flip, source=a.source)
print(f"Camera: {cam.kind}", flush=True)
rule = aim.FireRule(a.tolerance, a.lock_frames, a.min_height, a.cooldown, a.max_bursts)
focal = aim.focal_px(a.width, a.hfov)
tracker = aim.YawTracker(a.yaw_gain, a.max_yaw, a.deadband, a.yaw_ff, lead=a.lead, hfov_deg=a.hfov)
walker = aim.RangeTracker()     # --follow: is the person walking toward/away from us, and how fast
follower = aim.FollowController(a.follow_dist, a.follow_band, a.follow_gain, a.max_speed, a.max_back, a.accel)
course = 0.0                    # --follow: direction it's flying (radians from north)
if a.follow:
    print(f"Follow: keep {a.follow_dist:.1f} m from the person, max {a.max_speed:.1f} m/s, "
          f"leash {a.leash:.0f} m", flush=True)
writer = None
if a.port:
    mjpeg.start(a.port)
    print(f"Video: http://raspberrypi.local:{a.port}", flush=True)


def draw(frame, tgt, err, yaw_deg, status, firing, rng=None, fwd=0.0):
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
    bottom = f"yaw {yaw_deg:+.0f} deg/s  offset {err:+.2f}" if tgt is not None else \
        f"lost: searching, yaw {yaw_deg:+.0f} deg/s" if yaw_deg else "no target -> hold"
    if a.follow and rng is not None:
        bottom += f"  ~{rng:.1f} m  fwd {fwd:+.1f} m/s"
        if aim.box_cut_off(tgt[1], tgt[3], H):
            bottom += "  (cut off: no closer)"
    cv2.putText(frame, bottom, (8, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
    if firing:
        cv2.putText(frame, "FIRE", (W - 90, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)


# ---------------- Main loop ----------------
print("Running. Ctrl+C to stop.", flush=True)
hold = None            # (north, east, down) latched when Offboard starts; moves with --follow
home = None            # where Offboard started (centre of the --follow leash)
moving = False         # --follow: flying toward/away from the person right now
last_seen, last_yaw = 0.0, 0.0   # --follow search: when the target was last seen, and the turn then
tgt = None             # person being tracked (kept until someone is clearly nearer)
frames, last_print, fps, t_prev = 0, 0.0, 0.0, time.time()
try:
    while True:
        t0 = time.time()
        frame = cam.read()
        if frame is None:
            print("End of video.", flush=True)
            break
        H, W = frame.shape[:2]
        tgt = aim.pick_target(detector.detect(frame), tgt, a.switch_ratio)

        err, yaw_deg, rng, fwd, bearing = None, 0.0, None, 0.0, 0.0
        if tgt is not None:
            x, y, w, h = tgt[:4]
            err = aim.offset(x + w / 2, W, a.aim_x)
            bearing = aim.bearing_rad(x + w / 2, W, focal)
            heading = math.degrees(vehicle.heading) if vehicle and vehicle.heading is not None else None
            yaw_deg = tracker.update(err, math.degrees(bearing), heading)
            if a.follow:
                rng = aim.estimate_range(h, focal)
                clipped = aim.box_cut_off(y, h, H)      # head or feet cut off: range guess unreliable
                if clipped and vehicle and vehicle.has_position():
                    # feet out of view: they're closer than where feet leave the image, whatever the box says
                    r_cut = aim.cut_off_range(-vehicle.position[2], a.tilt, H, focal)
                    rng = min(rng, r_cut) if r_cut else rng
                # how fast the drone is really flying toward them (Pixhawk's velocity, not what we asked for:
                # the leash or acceleration can make those differ)
                own = 0.0
                if vehicle and vehicle.heading is not None:
                    c = vehicle.heading + bearing
                    own = vehicle.velocity[0] * math.cos(c) + vehicle.velocity[1] * math.sin(c)
                # box cut off: distance guess unusable, keep the last walking speed if they were coming at us
                person_speed = min(walker.speed, 0.0) if clipped else walker.update(rng, own)
                fwd = follower.update(rng, err, clipped, person_speed)
                if vehicle and vehicle.heading is not None:
                    course = vehicle.heading + bearing     # straight at them, not just where the camera points
                last_seen, last_yaw = t0, yaw_deg
        elif a.follow:
            fwd = follower.update(None)                      # lost them: slow to a stop (no lurch)
        if tgt is None and a.follow and t0 - last_seen < a.search_time:
            # just lost them (walked past?): keep turning their way, at least 20 deg/s, don't move
            yaw_deg = math.copysign(min(max(abs(last_yaw), 20.0), a.max_yaw), last_yaw) if last_yaw else 0.0

        # --- supervisor: may the pump fire? ---
        if vehicle:
            in_ctrl = vehicle.in_control()
            allowed = a.fire and in_ctrl and vehicle.armed
        else:
            in_ctrl = False
            allowed = a.fire
        h_frac = tgt[3] / H if tgt is not None else 0.0
        aim_err = tracker.predicted_err if tgt is not None else None   # fire where they're about to be
        if rule.update(aim_err, h_frac, allowed):
            pump.burst(a.burst)
        firing = bool(pump and pump.busy())

        # --- send to PX4 (always streaming, so Offboard can be switched on) ---
        if vehicle:
            yaw_rad = math.radians(yaw_deg)
            if in_ctrl:
                if hold is None and vehicle.has_position():
                    hold = home = vehicle.position
                    print(f"OFFBOARD: holding N {hold[0]:.1f} E {hold[1]:.1f} D {hold[2]:.1f}", flush=True)
            else:
                hold = home = None
                moving = False
            if hold is not None and fwd != 0.0 and vehicle.has_position() and vehicle.heading is not None:
                # --follow: fly toward the person, at the height Offboard started at
                n, e, _ = vehicle.position
                vn, ve = aim.leash(fwd * math.cos(course), fwd * math.sin(course),
                                   n, e, home[0], home[1], a.leash)
                vehicle.send_velocity_alt_and_yaw(vn, ve, hold[2], yaw_rad)
                moving = True
            elif hold is not None:
                if moving and vehicle.has_position():   # stopped following: hold where it is now
                    hold = (vehicle.position[0], vehicle.position[1], hold[2])
                    moving = False
                vehicle.send_hold_and_yaw(*hold, yaw_rad)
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
        draw(frame, tgt, err or 0.0, yaw_deg, status, firing, rng, fwd)
        if a.port:
            mjpeg.publish(frame)
        if a.save:
            if writer is None:
                writer = cv2.VideoWriter(a.save, cv2.VideoWriter_fourcc(*"mp4v"), RATE_HZ, (W, H))
            writer.write(frame)
        if now - last_print > 0.5:
            who = tgt[5] if tgt is not None else "no target"
            follow = f"  ~{rng:4.1f} m  fwd {fwd:+.1f} m/s  them {walker.speed:+.1f} m/s" if rng is not None else ""
            if rng is not None and aim.box_cut_off(tgt[1], tgt[3], H):
                follow += f"  cut off (box y {tgt[1]:.0f}-{tgt[1] + tgt[3]:.0f} of {H})"
            print(f"{fps:4.1f} fps  {status:<58} {who:<14} yaw {yaw_deg:+5.1f} deg/s{follow}", flush=True)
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
    print(f"Stopped: pump off, sent hold. Bursts fired: {rule.bursts}")
