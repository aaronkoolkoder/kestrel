#!/usr/bin/env python3
"""Runs the REAL flight/turret.py or flight/face_follow.py against PX4 SITL, with the Pi's
camera and face detector replaced by a model:

  * Virtual OV5647: 640x480, aim.HFOV_DEG wide (90 x 74 deg), 30 fps, frames ~60 ms old.
    It projects a simulated person's face into the image using the drone's REAL attitude
    and position from PX4 (so the drone's own turning, tilting and drifting show up).
  * Virtual YuNet: finds the drawn face in whatever image it is given (shrunk frame or
    close-up window) if it's at least 10 px wide there, +-0.75 px jitter, misses 3%,
    takes 48 ms like on the Pi 4. The real detectors.FaceFinder / FaceDetector run on top.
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

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "vision"))
sys.path.insert(0, os.path.join(ROOT, "flight"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import aim  # noqa: E402
import camera as real_camera   # noqa: E402
import vehicle as real_vehicle  # noqa: E402
from scenarios import FACE_HEIGHT, SCENARIOS, STALL_AT  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("scenario", choices=SCENARIOS)
ap.add_argument("--log", required=True)
ap.add_argument("--tilt", type=float, default=0.0, help="camera tilted down this many degrees")
ap.add_argument("--drift", type=float, default=0.0,
                help="m/s the drone sinks while asked for no climb (logs 111 and 113: 0.03-0.06)")
ap.add_argument("--latency", type=float, default=0.06)
ap.add_argument("--detect-ms", type=float, default=48.0)
ap.add_argument("--miss", type=float, default=0.03, help="share of frames where the face isn't found (0.3 = like in flight)")
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("extra", nargs=argparse.REMAINDER, help="-- then extra args for the script")
a = ap.parse_args()
script, person, duration, _alt, _desc = SCENARIOS[a.scenario]
stall_at = STALL_AT.get(a.scenario)
rng = random.Random(a.seed)

W, H = 640, 480
HFOV = math.radians(aim.HFOV_DEG)
F = (W / 2) / math.tan(HFOV / 2)          # focal length in pixels (320 at 90 deg)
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

    def _attitude(self, msg):
        super()._attitude(msg)
        self.roll, self.pitch = msg.roll, msg.pitch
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
        super().send_velocity(vx, vy, vz + a.drift, yaw_rate)

    def send_hold_and_yaw(self, north, east, down, yaw_rate, vz=0.0):
        self._log(0.0, yaw_rate)
        super().send_hold_and_yaw(north, east, down, yaw_rate, vz)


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
    x, y, *z = person(max(0.0, t_scn))              # optional third value: face height
    _, n0, e0, yaw0 = start
    c, s = math.cos(yaw0), math.sin(yaw0)
    return n0 + c * x - s * y, e0 + s * x + c * y, -(z[0] if z else FACE_HEIGHT)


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
        S.truth["det"] = 0
        frame = np.full((H, W, 3), 90, np.uint8)
        if "box" in S.truth:
            x, y, w, h = map(int, S.truth["box"])
            frame[max(0, y):max(0, y + h), max(0, x):max(0, x + w)] = (150, 180, 220)
        return frame

    def close(self):
        print(f"SIM: camera closed (stalled={self.stalled})", flush=True)


FACE_BGR = np.array((150, 180, 220), np.int16)
MIN_FACE_PX = 10       # YuNet needs a face about this wide in the image it is GIVEN


class SimYuNet:
    """Stands in for YuNet. Like the real one it only works on the image it is handed (the
    shrunk whole frame or a full-resolution close-up window): it finds the drawn face there
    and needs it MIN_FACE_PX wide, so the shrink-vs-window difference shows up for real.
    Takes --detect-ms (48 ms on the Pi 4), +-0.75 px jitter, misses --miss of the faces (3%)."""

    def setScoreThreshold(self, t): pass
    def setInputSize(self, s): pass

    def detect(self, img):
        time.sleep(a.detect_ms / 1000)
        mask = (np.abs(img.astype(np.int16) - FACE_BGR).max(axis=2) < 30).astype(np.uint8)
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        ih, iw = mask.shape
        rows = []
        for x, y, w, h, _area in stats[1:n]:
            seen = min(w * 1.2 / h, h / (1.2 * w))                    # < 1 if cut off by the edge
            if w < MIN_FACE_PX or seen < 0.75 or rng.random() < a.miss:
                continue
            r = np.zeros(15, np.float32)
            u, v = x + w / 2 + rng.gauss(0, 0.75), y + h / 2 + rng.gauss(0, 0.75)
            w = w * (1 + rng.gauss(0, 0.03))
            r[:4] = (u - w / 2, v - 0.6 * w, w, 1.2 * w)
            r[14] = 0.9
            rows.append(r)
        if rows and S.truth is not None:
            S.truth["det"] = 1
        return 1, (np.array(rows) if rows else None)


cam_mod = types.ModuleType("camera")
cam_mod.Camera, cam_mod.CameraStalled = SimCamera, real_camera.CameraStalled
sys.modules["camera"] = cam_mod
import faces  # noqa: E402
faces.load_models = lambda: (SimYuNet(), None)
faces.load_db = lambda: {}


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
