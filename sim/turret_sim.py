#!/usr/bin/env python3
"""Run this repo's real flight/turret.py against the virtual sim, with no changes to turret.py.

Started by sim/run.py (or: python3 flight/turret.py --sim). Two things are swapped in first:
  camera.Camera -> SimCamera   frames come from simulator.py instead of the Pi camera
  pump.Pump     -> SimPump     "fires" by telling simulator.py, which checks whether the water hit

Everything else (YOLO detection, target picking, aiming, following, fire rule, MAVLink to PX4)
is the real Kestrel code from this checkout, as it is on disk right now (uncommitted edits too).

  python3 sim/turret_sim.py                   # defaults below
  python3 sim/turret_sim.py --follow          # any turret.py option works
  python3 sim/turret_sim.py --no-fire         # track only, never fire

Defaults added unless you give them: --device udpin:127.0.0.1:14541 --fire --port 8000
"""
import json
import os
import runpy
import sys
import time
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
KESTREL = os.path.dirname(HERE)
TURRET = os.path.join(KESTREL, "flight", "turret.py")


def describe(path):
    """'sim @ bbb1cde Organize repo (+ uncommitted changes)', or '' if it isn't a git checkout."""
    import subprocess
    try:
        git = lambda *c: subprocess.run(["git", "-C", path, *c], capture_output=True, text=True, timeout=5).stdout.strip()
        head = git("log", "-1", "--format=%h %s")
        if not head:
            return ""
        dirty = git("status", "--porcelain", "--untracked-files=no", "--", "flight", "vision")
        return f"{git('rev-parse', '--abbrev-ref', 'HEAD')} @ {head}" + ("  (+ uncommitted changes)" if dirty else "")
    except Exception:
        return ""


print(f"Kestrel code: {KESTREL}", flush=True)
print(f"              {describe(KESTREL) or '(not a git checkout)'}", flush=True)
SIM = os.environ.get("KESTREL_SIM", "http://127.0.0.1:8090")

sys.path[:0] = [os.path.join(KESTREL, "vision"), os.path.join(KESTREL, "flight")]
import camera  # noqa: E402  (Kestrel's)
import mjpeg   # noqa: E402  (Kestrel's)
import pump    # noqa: E402  (Kestrel's)


class SimCamera:
    """Same interface as Kestrel's Camera; reads the newest frame from simulator.py."""

    def __init__(self, width=640, height=480, usb_index=0, flip=False, source=None):
        self.kind = f"sim:{SIM}"
        self.seq = -1
        self.warned = 0.0

    def read(self):
        while True:
            try:
                with urllib.request.urlopen(f"{SIM}/frame.jpg?after={self.seq}", timeout=5) as r:
                    self.seq = int(r.headers.get("X-Seq", self.seq + 1))
                    data = np.frombuffer(r.read(), np.uint8)
                return cv2.imdecode(data, cv2.IMREAD_COLOR)
            except Exception as e:
                if time.time() - self.warned > 3:
                    print(f"(waiting for simulator.py at {SIM}: {e})", flush=True)
                    self.warned = time.time()
                time.sleep(0.5)

    def close(self):
        pass


class SimPump(pump.Pump):
    """Kestrel's Pump in fake mode, plus a note to the sim on every burst."""

    def __init__(self, pin=18, fake=True, log=print):
        super().__init__(pin, fake=True, log=log)

    def burst(self, seconds=0.3):
        started = super().burst(seconds)
        if started:
            try:
                req = urllib.request.Request(f"{SIM}/fire", data=json.dumps({"seconds": seconds}).encode(),
                                             method="POST", headers={"Content-Type": "application/json"})
                urllib.request.urlopen(req, timeout=1).close()
            except Exception as e:
                print(f"(could not tell sim about burst: {e})", flush=True)
        return started


class TurretViewSender:
    """Sends turret.py's annotated frames (boxes, crosshair, status) to simulator.py for its window.
    Runs in its own thread and only ever sends the newest frame, so it can't slow turret.py down."""

    def __init__(self):
        import threading
        self.cond = threading.Condition()
        self.jpg = None
        threading.Thread(target=self.run, daemon=True).start()

    def put(self, frame):
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.cond:
                self.jpg = jpg.tobytes()
                self.cond.notify()

    def run(self):
        while True:
            with self.cond:
                self.cond.wait_for(lambda: self.jpg is not None)
                jpg, self.jpg = self.jpg, None
            try:
                req = urllib.request.Request(f"{SIM}/turret.jpg", data=jpg, method="POST",
                                             headers={"Content-Type": "image/jpeg"})
                urllib.request.urlopen(req, timeout=1).close()
            except Exception:
                time.sleep(0.5)


_view = TurretViewSender()
_publish = mjpeg.publish


def publish_and_send(frame, *args, **kw):
    _view.put(frame)
    return _publish(frame, *args, **kw)


class PiSpeed:
    """Makes YOLO take as long as it does on a Raspberry Pi 4 (NCNN, 320 px: ~120 ms), so the
    sim scores what the Pi can actually do, not what a laptop can. --laptop-speed turns it off."""

    def __init__(self, cls, seconds):
        self.cls, self.seconds = cls, seconds

    def __call__(self, *args, **kw):
        det = self.cls(*args, **kw)
        inner, s = det.detect, self.seconds

        def detect(frame):
            t0 = time.time()
            out = inner(frame)
            time.sleep(max(0.0, s - (time.time() - t0)))
            return out
        det.detect = detect
        return det


camera.Camera = SimCamera
pump.Pump = SimPump
mjpeg.publish = publish_and_send   # turret.py calls this once per frame with the annotated image

import argparse  # noqa: E402
import math      # noqa: E402

sys.path.insert(0, HERE)
import controllers  # noqa: E402
import aim          # noqa: E402  (Kestrel's)

# sim-only options; everything else goes to turret.py untouched
sp = argparse.ArgumentParser(add_help=False)
sp.add_argument("--no-fire", action="store_true")
sp.add_argument("--controller", default="p", choices=["p", "pi"],
                help="p = Kestrel's own (default); pi = experimental P+I from sim/controllers.py")
sp.add_argument("--ki", type=float, default=25.0, help="PI only: integral gain")
sp.add_argument("--leak", type=float, default=0.3, help="PI only: I-term fade per second when centred")
sp.add_argument("--laptop-speed", action="store_true",
                help="run YOLO as fast as this computer can (default: slowed to Raspberry Pi 4 speed)")
sp.add_argument("--pi-detect-s", type=float, default=0.12, help="seconds per YOLO frame on the Pi 4")
sp.add_argument("--range-limit", action="store_true",
                help="only fire when the person is within the sim's --spray-range (sets turret --min-height)")
if "-h" in sys.argv[1:] or "--help" in sys.argv[1:]:
    print(__doc__)
    sp.print_help()
    print("\nturret.py options:")
sim_opts, args = sp.parse_known_args(sys.argv[1:])
no_fire = sim_opts.no_fire
if not sim_opts.laptop_speed:
    import detectors  # noqa: E402  (Kestrel's)
    detectors.PersonDetector = PiSpeed(detectors.PersonDetector, sim_opts.pi_detect_s)
    detectors.FaceDetector = PiSpeed(detectors.FaceDetector, sim_opts.pi_detect_s)
    print(f"Pi 4 speed: YOLO takes {sim_opts.pi_detect_s * 1000:.0f} ms a frame (--laptop-speed to turn off)", flush=True)

ctrl = controllers.make(sim_opts.controller, sim_opts.ki, sim_opts.leak)
if ctrl is not None:
    aim.yaw_rate_deg = ctrl     # turret.py calls aim.yaw_rate_deg(...) each frame
    print(f"Controller: PI (ki={sim_opts.ki}, leak={sim_opts.leak}) from sim/controllers.py", flush=True)
else:
    print("Controller: Kestrel's own P controller", flush=True)


def sim_config(wait=120):
    t0 = time.time()
    while True:
        try:
            with urllib.request.urlopen(f"{SIM}/config", timeout=2) as r:
                return json.loads(r.read())
        except Exception:
            if time.time() - t0 > wait:
                raise SystemExit(f"--range-limit: simulator.py not reachable at {SIM}")
            time.sleep(0.5)


if sim_opts.range_limit and "--min-height" not in args:
    c = sim_config()
    f = (c["width"] / 2) / math.tan(math.radians(c["hfov"]) / 2)
    min_h = f * 1.75 / c["spray_range"] / c["height"]   # a 1.75 m person's box at spray range
    args += ["--min-height", f"{min_h:.3f}"]
    print(f"Range limit: fire only at people within {c['spray_range']:.1f} m "
          f"(box >= {min_h:.0%} of image height)", flush=True)

if "--device" not in args and "--dry-run" not in args:
    args += ["--device", "udpin:127.0.0.1:14541"]
if "--fire" not in args and not no_fire:
    args += ["--fire"]
if "--port" not in args:
    args += ["--port", "8000"]

print(f"Kestrel turret.py (real code) <- virtual camera {SIM}", flush=True)
sys.argv = [TURRET] + args
runpy.run_path(TURRET, run_name="__main__")
