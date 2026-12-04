#!/usr/bin/env python3
"""Runs the REAL flight/turret.py or flight/face_follow.py against PX4 SITL, with the Pi's
camera and face detector replaced by a model:

  * Virtual OV5647: 640x480, 53.5 x 41.4 deg field of view, 30 fps, frames ~60 ms old.
    It projects a simulated person's face into the image using the drone's REAL attitude
    and position from PX4 (so the drone's own turning, tilting and drifting show up).
  * Virtual YuNet: sees the face if it's in frame and at least 20 px wide (about 5 m),
    +-1.5 px jitter, misses 3% of frames, takes 48 ms like on the Pi 4.
  * Camera stall (optional): from --stall-at s, read() blocks for 3 s then raises
    CameraStalled, like Picamera2 did on the drone.

Everything else (aiming maths, MAVLink, fire rule, failsafe handling) is the real code.
Started by sim/run_sim.py; writes one CSV row per command sent to PX4.
"""
import argparse
import csv
import math
import os
import random
import runpy
import sys
import threading
import time
import types
from collections import deque

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "vision"))
sys.path.insert(0, os.path.join(ROOT, "flight"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import camera as real_camera   # noqa: E402
import vehicle as real_vehicle  # noqa: E402
from scenarios import FACE_HEIGHT, SCENARIOS, STALL_AT  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("scenario", choices=SCENARIOS)
ap.add_argument("--log", required=True)
ap.add_argument("--tilt", type=float, default=0.0, help="camera tilted down this many degrees")
ap.add_argument("--latency", type=float, default=0.06)
ap.add_argument("--detect-ms", type=float, default=48.0)
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("extra", nargs=argparse.REMAINDER, help="-- then extra args for the script")
a = ap.parse_args()
script, person, duration, _alt, _desc = SCENARIOS[a.scenario]
stall_at = STALL_AT.get(a.scenario)
rng = random.Random(a.seed)

W, H = 640, 480
HFOV = math.radians(53.5)
F = (W / 2) / math.tan(HFOV / 2)          # focal length in pixels (~635)
FACE_W = 0.16                              # m


class S:                                   # shared sim state
    vehicle = None
    hist = deque(maxlen=400)               # (t, roll, pitch, yaw, n, e, d)
    start = None                           # (t0, n0, e0, yaw0) when Offboard began
    truth = None                           # what the camera "saw" in the last frame
    rows = []
    cmd_time = None


# ---------- vehicle: keep the real class, also record attitude history ----------
class SimVehicle(real_vehicle.Vehicle):
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        S.vehicle = self
        self.roll = self.pitch = 0.0
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     511, 0, 30, 20000, 0, 0, 0, 0, 0)   # ATTITUDE at 50 Hz
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     511, 0, 32, 20000, 0, 0, 0, 0, 0)   # LOCAL_POSITION_NED at 50 Hz

    def _rx(self):
        mav = self.mavutil.mavlink
        last_hb = 0
        while True:
            if time.time() - last_hb > 1:
                self.m.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = time.time()
            msg = self.m.recv_match(type=["HEARTBEAT", "LOCAL_POSITION_NED", "ATTITUDE"], blocking=True, timeout=0.5)
            if msg is None or msg.get_srcSystem() != self.m.target_system:
                continue
            kind = msg.get_type()
            if kind == "HEARTBEAT" and msg.get_srcComponent() == self.m.target_component:
                self.mode = self.mavutil.mode_string_v10(msg)
                self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            elif kind == "LOCAL_POSITION_NED":
                self.position = (msg.x, msg.y, msg.z)
                self.position_time = time.time()
            elif kind == "ATTITUDE":
                self.heading, self.roll, self.pitch = msg.yaw, msg.roll, msg.pitch
                if self.position:
                    S.hist.append((time.time(), msg.roll, msg.pitch, msg.yaw, *self.position))

    def _log(self, vx, yaw_rate):
        S.cmd_time = time.time()
        tr = S.truth or {}
        t0 = S.start[0] if S.start else None
        S.rows.append({
            "t": round(time.time(), 3), "t_scn": round(time.time() - t0, 3) if t0 else "",
            "mode": self.mode, "in_ctrl": int(self.in_control()),
            "true_off": tr.get("off", ""), "true_bearing": tr.get("bearing", ""),
            "true_v": tr.get("v", ""), "dist": tr.get("dist", ""), "face_frac": tr.get("frac", ""),
            "detected": tr.get("det", 0), "cmd_vx": round(vx, 3), "cmd_yaw": round(math.degrees(yaw_rate), 2),
        })

    def send_velocity(self, vx, vy, vz, yaw_rate):
        self._log(vx, yaw_rate)
        super().send_velocity(vx, vy, vz, yaw_rate)

    def send_hold_and_yaw(self, north, east, down, yaw_rate):
        self._log(0.0, yaw_rate)
        super().send_hold_and_yaw(north, east, down, yaw_rate)


real_vehicle.Vehicle = SimVehicle


# ---------- world ----------
def state_at(t):
    """Drone state (roll, pitch, yaw, n, e, d) as of time t (nearest sample)."""
    best = None
    for s in reversed(S.hist):
        best = s
        if s[0] <= t:
            break
    return best[1:] if best else None


def person_ned(t_scn, start):
    x, y = person(max(0.0, t_scn))
    _, n0, e0, yaw0 = start
    c, s = math.cos(yaw0), math.sin(yaw0)
    return n0 + c * x - s * y, e0 + s * x + c * y, -FACE_HEIGHT


def look(state, face):
    """Project the face into the camera. Returns dict with pixel box and truth values."""
    roll, pitch, yaw, n, e, d = state
    v = np.array([face[0] - n, face[1] - e, face[2] - d])
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    R = np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],      # body -> NED
                  [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                  [-sp, sr * cp, cr * cp]])
    b = R.T @ v
    tl = math.radians(a.tilt)
    cx = b[0] * math.cos(tl) + b[2] * math.sin(tl)       # along the lens
    cyy = b[1]
    cz = -b[0] * math.sin(tl) + b[2] * math.cos(tl)      # down in the image
    dist = math.hypot(v[0], v[1])
    bearing = math.degrees(math.atan2(v[1], v[0]) - yaw)
    bearing = (bearing + 180) % 360 - 180
    out = {"dist": round(dist, 3), "bearing": round(bearing, 2)}
    if cx < 0.3:
        return out
    u, vv, w = W / 2 + F * cyy / cx, H / 2 + F * cz / cx, F * FACE_W / cx
    out.update(off=round((u - W / 2) / (W / 2), 4), v=round((vv - H / 2) / (H / 2), 4), frac=round(w / W, 4),
               box=(u - w / 2, vv - 0.6 * w, w, 1.2 * w))
    return out


# ---------- virtual camera ----------
class SimCamera:
    TIMEOUT = 3.0

    def __init__(self, width=640, height=480, *args, **kw):
        self.kind = "simulated OV5647"
        self.next_t = time.time()
        self.stalled = False

    def read(self, timeout=None):
        v = S.vehicle
        while not S.hist:
            time.sleep(0.05)
        if S.start is None and v is not None and v.in_control() and v.position:
            S.start = (time.time(), v.position[0], v.position[1], v.heading)
            print(f"SIM: Offboard started, person scenario '{a.scenario}' begins", flush=True)
        t_scn = time.time() - S.start[0] if S.start else 0.0
        if S.start and t_scn > duration:
            raise KeyboardInterrupt
        if stall_at is not None and S.start and t_scn >= stall_at:
            time.sleep(self.TIMEOUT)                       # Picamera2 gives nothing...
            self.stalled = True
            raise real_camera.CameraStalled(f"no frame from the camera for {self.TIMEOUT:g} s")
        now = time.time()
        if now < self.next_t:                              # sensor runs at 30 fps
            time.sleep(self.next_t - now)
        self.next_t = max(self.next_t + 1 / 30, time.time())
        st = state_at(time.time() - a.latency)
        # before Offboard the person stands at their t=0 spot, relative to the drone now
        start = S.start or (0, st[3], st[4], st[2])
        S.truth = look(st, person_ned(t_scn, start))
        frame = np.full((H, W, 3), 90, np.uint8)
        if "box" in S.truth:
            x, y, w, h = map(int, S.truth["box"])
            frame[max(0, y):max(0, y + h), max(0, x):max(0, x + w)] = (150, 180, 220)
        return frame

    def close(self):
        print(f"SIM: camera closed (stalled={self.stalled})", flush=True)


def detect_truth():
    """What YuNet would report for the last frame: list of (x, y, w, h)."""
    time.sleep(a.detect_ms / 1000)
    tr = S.truth
    tr["det"] = 0
    if "box" not in tr:
        return []
    x, y, w, h = tr["box"]
    u, v = x + w / 2, y + h / 2
    if w < 20 or not (w * 0.25 < u < W - w * 0.25 and h * 0.25 < v < H - h * 0.25):
        return []
    if rng.random() < 0.03:
        return []
    tr["det"] = 1
    u += rng.gauss(0, 1.5)
    v += rng.gauss(0, 1.5)
    w *= 1 + rng.gauss(0, 0.03)
    h = 1.2 * w
    return [(u - w / 2, v - h / 2, w, h)]


class SimYuNet:                     # face_follow.py uses the raw YuNet API
    def setScoreThreshold(self, t): pass
    def setInputSize(self, s): self.sx, self.sy = W / s[0], H / s[1]

    def detect(self, img):
        dets = detect_truth()
        if not dets:
            return 1, None
        out = np.zeros((len(dets), 15), np.float32)
        for i, (x, y, w, h) in enumerate(dets):
            out[i, :4] = (x / self.sx, y / self.sy, w / self.sx, h / self.sy)
            out[i, 14] = 0.9
        return 1, out


class SimFaceDetector:              # turret.py uses detectors.FaceDetector
    def __init__(self, *a_, **k): pass

    def detect(self, frame):
        return [(x, y, w, h, 0.9, "face 0.90") for x, y, w, h in detect_truth()]


cam_mod = types.ModuleType("camera")
cam_mod.Camera, cam_mod.CameraStalled = SimCamera, real_camera.CameraStalled
sys.modules["camera"] = cam_mod
import faces  # noqa: E402
faces.load_models = lambda: (SimYuNet(), None)
faces.load_db = lambda: {}
import detectors  # noqa: E402
detectors.FaceDetector = SimFaceDetector


def write_log():
    if not S.rows:
        return
    with open(a.log, "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(S.rows[0]))
        wr.writeheader()
        wr.writerows(S.rows)


# The scripts call os._exit(3) after a camera stall: save the log first.
_real_exit = os._exit
os._exit = lambda code: (write_log(), print(f"SIM: script exited with code {code}", flush=True), _real_exit(code))

extra = a.extra[1:] if a.extra[:1] == ["--"] else a.extra
path = os.path.join(ROOT, "flight", "turret.py" if script == "turret" else "face_follow.py")
sys.argv = [path, "--device", "udpin:0.0.0.0:14540", "--port", "0"] + \
           (["--detect", "face", "--fire", "--fake-pump", "--rate", "15"] if script == "turret" else []) + extra
print("SIM: running", " ".join(sys.argv), flush=True)
try:
    runpy.run_path(path, run_name="__main__")
finally:
    write_log()
