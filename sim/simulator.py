#!/usr/bin/env python3
"""Kestrel virtual sim: a virtual world + camera wrapped around PX4 SITL, so the real turret.py
can be tested on a laptop with nothing plugged in.

Normally started by sim/run.py, which runs all three parts with a pass/fail verdict:
  python3 sim/run.py walk                  (or: python3 flight/turret.py --sim walk)
By hand, in three terminals:
  1. sim/px4.sh                                 PX4 flight controller, simulated (SIH)
  2. sim/.venv/bin/python sim/simulator.py      this: world, camera, virtual pilot -> http://localhost:8090
  3. sim/.venv/bin/python sim/turret_sim.py     the real flight/turret.py, fed by the virtual camera
"""
import argparse
import math
import os
import signal
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server  # noqa: E402
from bridge import Bridge, VirtualPilot  # noqa: E402
from world import SCENARIOS, Renderer, load_photo_sprites, make_people  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--scenario", default="walk", choices=list(SCENARIOS),
                help="; ".join(f"{k}: {v}" for k, v in SCENARIOS.items()))
ap.add_argument("--people-dir", help="folder of PNG cutout photos (transparent background) to use as people")
ap.add_argument("--hfov", type=float, default=54.0, help="camera horizontal field of view, deg (OV5647 ~54, Cam 3 Wide ~102 at 4:3)")
ap.add_argument("--tilt", type=float, default=15.0, help="camera tilted down, deg (Kestrel's recommended mount: 15)")
ap.add_argument("--width", type=int, default=640)
ap.add_argument("--height", type=int, default=480)
ap.add_argument("--fps", type=float, default=15.0)
ap.add_argument("--port", type=int, default=8090, help="viewer + camera feed port")
ap.add_argument("--px4-port", type=int, default=14540, help="PX4 SITL onboard MAVLink port")
ap.add_argument("--turret-port", type=int, default=14541, help="turret.py connects with --device udpin:127.0.0.1:THIS")
ap.add_argument("--no-pilot", action="store_true", help="don't arm/take off/switch modes; do it yourself in QGroundControl")
ap.add_argument("--alt", type=float, default=3.0, help="hover height, m")
ap.add_argument("--spray-range", type=float, default=7.0, help="metres the water reaches (measure yours: plan step 10)")
ap.add_argument("--duration", type=float, default=0, help="seconds of OFFBOARD before landing + verdict (0 = until Ctrl+C)")
ap.add_argument("--timeout", type=float, default=0,
                help="give up if OFFBOARD isn't reached within this many seconds (0 = wait forever)")
ap.add_argument("--gazebo", action="store_true",
                help="camera frames come from Gazebo (start it with sim/gazebo.sh) instead of the drawn world")
ap.add_argument("--window", action="store_true", help="show everything in a desktop window (q or Esc stops the run)")
ap.add_argument("--follow", action="store_true",
                help="turret.py is following (--follow): also score distance kept, and pass only if the "
                     "person is within spray range --range-pct %% of the time")
ap.add_argument("--range-pct", type=float, default=60.0)
ap.add_argument("--pass-pct", type=float, default=85.0, help="pass if the nearest visible person is within 5 deg this %% of the time")
a = ap.parse_args()


def log(s):
    print(time.strftime("%H:%M:%S"), s, flush=True)


people = make_people(a.scenario)
if a.people_dir:
    load_photo_sprites(people, a.people_dir)
renderer = Renderer(a.width, a.height, a.hfov, a.tilt)   # drawn world; in Gazebo mode only its geometry is used
gz = None
if a.gazebo:
    import gazebo  # noqa: E402
    gz = gazebo.GazeboLink(log)
bridge = Bridge(a.px4_port, a.turret_port, log)
pilot = None if a.no_pilot else VirtualPilot(bridge, log, a.alt)
hub = server.Hub()
hub.config = {"hfov": a.hfov, "tilt": a.tilt, "width": a.width, "height": a.height,
              "spray_range": a.spray_range, "scenario": a.scenario}
server.start(hub, a.port)
log(f"Scenario '{a.scenario}': {SCENARIOS[a.scenario]}")
log(f"Viewer: http://localhost:{a.port}    camera feed for turret: http://localhost:{a.port}/frame.jpg")
log(f"Waiting for PX4 on udp {a.px4_port} (start it with sim/px4.sh)")

T0 = time.time()
state = {"offboard_since": None, "scenario_t0": None, "errs": [], "dists": [], "poses": [], "bursts": [], "trail": {p.name: [] for p in people},
         "spray_until": 0.0, "last_report": 0.0}
lock = threading.Lock()


def on_fire(seconds):
    """turret.py fired the (simulated) pump: did the water hit anyone?"""
    t = scenario_time(time.time())
    cam = (gz.pose() if gz else None) or bridge.pose()
    gt = renderer.ground_truth(cam, people, t)
    best = None
    for g in gt:
        lateral = abs(math.sin(math.radians(g["offset_deg"]))) * g["dist"]   # metres off the spray line
        if abs(g["offset_deg"]) < 90 and (best is None or lateral < best[1]):
            best = (g, lateral)
    if best is None:
        result = "miss (nobody in front)"
        hit = False
    else:
        g, lateral = best
        hit = lateral < 0.35 and g["dist"] <= a.spray_range
        if hit:
            result = f"HIT {g['name']} at {g['dist']:.1f} m ({lateral:.2f} m off centre)"
        elif g["dist"] > a.spray_range:
            result = f"miss: {g['name']} is {g['dist']:.1f} m away, spray reaches {a.spray_range:.1f} m"
        else:
            result = f"miss: {g['name']} {lateral:.2f} m off the spray line"
    with lock:
        state["bursts"].append(hit)
        state["spray_until"] = time.time() + seconds
    log(f"BURST {len(state['bursts'])}: {result}")


hub.on_fire = on_fire


def scenario_time(now):
    """People hold their start positions until the first OFFBOARD handover, so takeoff time
    doesn't change the test."""
    t0 = state["scenario_t0"]
    return 0.0 if t0 is None else now - t0


def draw_map(cam, gt, spraying):
    S, R = 480, 20.0          # pixels, metres from centre to edge
    m = np.full((S, S, 3), 28, np.uint8)
    k = S / 2 / R

    def px(n, e):
        return int(S / 2 + (e - cam[1]) * k), int(S / 2 - (n - cam[0]) * k)

    for r in (5, 10, 15, 20):
        cv2.circle(m, (S // 2, S // 2), int(r * k), (55, 55, 55), 1, cv2.LINE_AA)
        cv2.putText(m, f"{r} m", (S // 2 + 3, S // 2 - int(r * k) + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1)
    yaw = cam[3]
    half = math.atan((a.width / 2) / renderer.f)
    for s in (-1, 1):
        ang = yaw + s * half
        cv2.line(m, (S // 2, S // 2), (int(S / 2 + math.sin(ang) * R * k), int(S / 2 - math.cos(ang) * R * k)),
                 (90, 90, 40), 1, cv2.LINE_AA)
    cv2.circle(m, (S // 2, S // 2), int(a.spray_range * k), (120, 70, 30), 1, cv2.LINE_AA)
    if spraying:
        end = (int(S / 2 + math.sin(yaw) * a.spray_range * k), int(S / 2 - math.cos(yaw) * a.spray_range * k))
        cv2.line(m, (S // 2, S // 2), end, (255, 180, 60), 3, cv2.LINE_AA)
    for p, g in zip(people, gt):
        tr = state["trail"][p.name]
        for i in range(1, len(tr)):
            cv2.line(m, px(*tr[i - 1]), px(*tr[i]), (70, 70, 120), 1, cv2.LINE_AA)
        c = (60, 220, 60) if g["visible"] else (60, 60, 220)
        cv2.circle(m, px(g["n"], g["e"]), 6, c, -1, cv2.LINE_AA)
        cv2.putText(m, f"{g['name']} {g['dist']:.1f}m {g['offset_deg']:+.0f}deg", (px(g["n"], g["e"])[0] + 8,
                    px(g["n"], g["e"])[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)
    hx, hy = px(0.0, 0.0)                 # take-off spot (centre of turret.py's --follow leash)
    cv2.drawMarker(m, (hx, hy), (160, 160, 160), cv2.MARKER_TILTED_CROSS, 10, 1, cv2.LINE_AA)
    cv2.putText(m, "home", (hx + 7, hy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (160, 160, 160), 1)
    tip = (int(S / 2 + math.sin(yaw) * 14), int(S / 2 - math.cos(yaw) * 14))
    l = (int(S / 2 + math.sin(yaw + 2.5) * 9), int(S / 2 - math.cos(yaw + 2.5) * 9))
    r = (int(S / 2 + math.sin(yaw - 2.5) * 9), int(S / 2 - math.cos(yaw - 2.5) * 9))
    cv2.fillConvexPoly(m, np.array([tip, l, r]), (255, 255, 255), cv2.LINE_AA)
    cv2.putText(m, "N", (S // 2 - 5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    return m


def window_frame(frame, mjpg_map, lines):
    """One image for the desktop window: turret.py's view | map, stats underneath."""
    view, label = frame, "camera (turret.py not sending its view yet)"
    if hub.turret_jpg is not None and time.time() - hub.turret_t < 2.0:
        img = cv2.imdecode(np.frombuffer(hub.turret_jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            view, label = img, "turret.py's view (real Kestrel code)"
    h = 480
    view = cv2.resize(view, (int(view.shape[1] * h / view.shape[0]), h))
    top = np.hstack([view, np.full((h, 6, 3), 50, np.uint8), cv2.resize(mjpg_map, (h, h))])
    text = [label + "   |   map, north up   |   q / Esc: stop"] + [l for l in lines if l]
    strip = np.full((22 * len(text) + 12, top.shape[1], 3), 20, np.uint8)
    for i, l in enumerate(text):
        col = (120, 230, 120) if "PASS" in l else (110, 110, 255) if "FAIL" in l else (220, 220, 220)
        cv2.putText(strip, l, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    return np.vstack([top, strip])


def smoothness(poses):
    """How shaky the flight was, from the drone's pose each frame:
      wobble   yaw jitter: RMS of the turn rate minus its 1 s average, deg/s (0 = perfectly smooth turning)
      starts   times it started flying (speed rose past 0.3 m/s)
      accel    RMS horizontal acceleration, m/s^2"""
    if len(poses) < 30:
        return None
    rates, speeds = [], []
    for (ta, na, ea, ya), (tb, nb, eb, yb) in zip(poses, poses[1:]):
        dt = max(tb - ta, 1e-3)
        rates.append(math.degrees((yb - ya + math.pi) % (2 * math.pi) - math.pi) / dt)
        speeds.append((tb, (nb - na) / dt, (eb - ea) / dt))
    k = max(1, int(a.fps / 2))
    wob = [rates[i] - sum(rates[i - k:i + k + 1]) / (2 * k + 1) for i in range(k, len(rates) - k)]
    wobble = math.sqrt(sum(w * w for w in wob) / len(wob))
    # velocity from 0.4 s apart (pose noise), then acceleration
    m = max(1, int(a.fps * 0.4))
    vel = [(speeds[i][0], sum(v[1] for v in speeds[i - m:i]) / m, sum(v[2] for v in speeds[i - m:i]) / m)
           for i in range(m, len(speeds), m)]
    acc = [math.hypot(b[1] - c[1], b[2] - c[2]) / max(b[0] - c[0], 1e-3) for c, b in zip(vel, vel[1:])]
    accel = math.sqrt(sum(x * x for x in acc) / len(acc)) if acc else 0.0
    starts, moving = 0, False
    for _, vn, ve in vel:
        sp = math.hypot(vn, ve)
        if not moving and sp > 0.3:
            starts, moving = starts + 1, True
        elif moving and sp < 0.15:
            moving = False
    return wobble, starts, accel


def summary():
    with lock:
        errs, bursts, dists, poses = list(state["errs"]), list(state["bursts"]), list(state["dists"]), list(state["poses"])
    if not errs:
        return "No OFFBOARD tracking data yet.", False
    within = 100.0 * sum(e <= 5.0 for e in errs) / len(errs)
    mean = sum(errs) / len(errs)
    hits = sum(bursts)
    ok = within >= a.pass_pct
    txt = (f"Tracking: nearest visible person within 5 deg {within:.0f}% of the time (pass >= {a.pass_pct:.0f}%), "
           f"mean error {mean:.1f} deg over {len(errs) / a.fps:.0f} s.\n")
    if a.follow and dists:
        in_range = 100.0 * sum(d <= a.spray_range for d in dists) / len(dists)
        ok = ok and in_range >= a.range_pct
        txt += (f"Following: {sum(dists) / len(dists):.1f} m from the person on average (closest {min(dists):.1f} m), "
                f"within spray range ({a.spray_range:.0f} m) {in_range:.0f}% of the time (pass >= {a.range_pct:.0f}%).\n")
    sm = smoothness(poses)
    if sm:
        txt += f"Smoothness: yaw wobble {sm[0]:.1f} deg/s, {sm[1]} stop-starts, acceleration {sm[2]:.2f} m/s^2 RMS.\n"
    txt += (f"Bursts: {len(bursts)} fired, {hits} hit.\n"
            f"RESULT: {'PASS' if ok else 'FAIL'}")
    return txt, ok


stop = threading.Event()
signal.signal(signal.SIGTERM, lambda *_: stop.set())
if pilot:
    threading.Thread(target=pilot.run, daemon=True).start()

WIN = f"Kestrel sim - {a.scenario}"
if a.window:
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
try:
    period = 1.0 / a.fps
    while not stop.is_set():
        t0 = time.time()
        if state["scenario_t0"] is None and bridge.mode == "OFFBOARD":
            state["scenario_t0"] = t0
            log("scenario clock started (people start moving)")
        t = scenario_time(t0)
        cam = bridge.pose()
        if gz:   # score against where the drone really is, not PX4's estimate of it
            truth = gz.pose()
            if truth:
                if t0 - state.get("last_yaw_report", 0) > 10 and bridge.connected():
                    diff = (math.degrees(cam[3] - truth[3]) + 180) % 360 - 180
                    log(f"heading: Gazebo {math.degrees(truth[3]) % 360:.1f} deg, PX4 thinks "
                        f"{math.degrees(cam[3]) % 360:.1f} deg ({diff:+.1f})")
                    state["last_yaw_report"] = t0
                cam = truth
        if gz:
            gz.move_people(people, t, face=cam)
            frame, t_frame = gz.latest()
            if frame is None or t0 - t_frame > 2.0:
                frame = np.zeros((a.height, a.width, 3), np.uint8)
                cv2.putText(frame, "waiting for the Gazebo camera (sim/gazebo.sh)", (20, a.height // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        else:
            frame = renderer.render(cam, people, t)
        gt = renderer.ground_truth(cam, people, t)
        for p, g in zip(people, gt):
            tr = state["trail"][p.name]
            if not tr or math.hypot(tr[-1][0] - g["n"], tr[-1][1] - g["e"]) > 0.3:
                tr.append((g["n"], g["e"]))
                del tr[:-200]

        offboard = bridge.mode == "OFFBOARD"
        if offboard and state["offboard_since"] is None:
            state["offboard_since"] = t0
        if not offboard:
            state["offboard_since"] = None
        nearest = min(gt, key=lambda g: g["dist"])
        # score against the nearest person the camera can see; nobody in view = lost everyone.
        # turret.py deliberately stays on its person unless someone is clearly nearer (box 1.3x
        # bigger = ~1.14x nearer), so aiming at anyone about as near as the nearest counts too.
        visible = [g for g in gt if g["visible"]]
        target = min(visible, key=lambda g: g["dist"]) if visible else nearest
        close = [g for g in visible if g["dist"] <= target["dist"] * 1.14]
        target = min(close, key=lambda g: abs(g["offset_deg"])) if close else target
        if offboard and t0 - state["offboard_since"] > 5.0:       # 5 s to settle onto the target
            with lock:
                state["errs"].append(abs(target["offset_deg"]))
                state["dists"].append(target["dist"])
                state["poses"].append((t0, cam[0], cam[1], cam[3]))

        ok1, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
        spraying = time.time() < state["spray_until"]
        the_map = draw_map(cam, gt, spraying)
        ok2, mjpg = cv2.imencode(".jpg", the_map, [cv2.IMWRITE_JPEG_QUALITY, 80])
        lines = [f"{'Gazebo' if gz else 'drawn'} world  scenario t={t:5.1f}s  PX4: {'connected' if bridge.connected() else 'NOT connected'}  mode {bridge.mode}"
                 f"{' ARMED' if bridge.armed else ''}  alt {-cam[2]:.1f} m  heading {math.degrees(cam[3]) % 360:.0f} deg",
                 f"turret.py: {'connected' if bridge.turret_connected() else 'not connected'}"
                 f"   pilot: {pilot.state if pilot else 'you (QGroundControl)'}",
                 f"nearest: {nearest['name']} {nearest['dist']:.1f} m, {nearest['offset_deg']:+.1f} deg off centre"
                 f"{'' if nearest['visible'] else ' (out of view)'}   drone {math.hypot(cam[0], cam[1]):.1f} m from home",
                 "", summary()[0]]
        hub.publish(jpg.tobytes(), mjpg.tobytes(), "\n".join(lines))
        if a.window:
            cv2.imshow(WIN, window_frame(frame, the_map, lines[:3] + summary()[0].split("\n")))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
                log("window closed: stopping")
                break

        if t0 - state["last_report"] > 5.0 and offboard:
            log(f"tracking: {nearest['name']} {nearest['offset_deg']:+.1f} deg off centre, {nearest['dist']:.1f} m"
                f"   (drone at N {cam[0]:+.1f} E {cam[1]:+.1f}, {math.hypot(cam[0], cam[1]):.1f} m from home)")
            state["last_report"] = t0
        if a.timeout and state["scenario_t0"] is None and t0 - T0 > a.timeout:
            log(f"TIMEOUT: never reached OFFBOARD in {a.timeout:.0f} s (pilot: {pilot.state if pilot else 'manual'})")
            break
        if a.duration and state["offboard_since"] and t0 - state["offboard_since"] > a.duration + 5.0:
            break
        time.sleep(max(0.0, period - (time.time() - t0)))
except KeyboardInterrupt:
    pass

if pilot:
    pilot.land()
    time.sleep(1.0)
txt, ok = summary()
print("\n" + txt, flush=True)
if a.window:
    cv2.destroyAllWindows()
    cv2.waitKey(1)
if gz:
    sys.stdout.flush()
    os._exit(0 if ok else 1)
sys.exit(0 if ok else 1)
