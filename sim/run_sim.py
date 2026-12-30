#!/usr/bin/env python3
"""Closed-loop simulation of turret.py / face_follow.py in PX4 SITL (Gazebo x500).

This plays the PILOT (arm, take off, flip to Offboard, land) and records what PX4 does,
while sim/fake_pi.py runs the real script with a virtual camera and face detector.

Start PX4 first (headless, as a daemon so it doesn't need a terminal):
  cd ~/PX4-Autopilot/build/px4_sitl_default/rootfs
  PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 HEADLESS=1 ../bin/px4 -d > /tmp/px4.log 2>&1 &
Then:
  python3 sim/run_sim.py                       # all scenarios
  python3 sim/run_sim.py turret_circle_jog     # just some
  python3 sim/run_sim.py turret_circle_jog --tag old -- --yaw-gain 40 --max-yaw 30   # other settings
  python3 sim/run_sim.py --yaw-probe           # how fast does PX4 really turn in Offboard?
  python3 sim/run_sim.py turret_side_step --miss 0.2 --seed 2   # face missed in 20% of frames, like in flight
Logs go to sim/out/: <scenario>[_tag]_px4.csv (what the drone did), _pi.csv (what the script saw/sent).
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import threading
import time

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from scenarios import SCENARIOS, STALL_AT  # noqa: E402

OUT = os.path.join(HERE, "out")
MAV = mavutil.mavlink
# PX4 custom modes: main mode in byte 2, sub mode in byte 3
POSCTL, OFFBOARD, AUTO, LOITER, LAND = 3, 6, 4, 3, 6

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("scenarios", nargs="*", help="names from sim/scenarios.py (default: all)")
ap.add_argument("--tag", default="", help="added to the log names (e.g. old, new)")
ap.add_argument("--tilt", type=float, default=0.0, help="camera tilted down, degrees")
ap.add_argument("--yaw-probe", action="store_true", help="measure the real Offboard yaw rate limit")
ap.add_argument("--miss", type=float, help="share of frames where the fake detector misses the face "
                "(fake_pi default 0.03; 0.2 is like the 2026-12-27 flights)")
ap.add_argument("--seed", type=int, help="random seed for the fake camera and detector (fake_pi default 1)")
ap.epilog = "Anything after -- goes to the flight script."
argv = sys.argv[1:]
cut = argv.index("--") if "--" in argv else len(argv)
a = ap.parse_args(argv[:cut])
a.extra = argv[cut + 1:]
os.makedirs(OUT, exist_ok=True)


class Pilot:
    def __init__(self):
        self.m = mavutil.mavlink_connection("udpin:0.0.0.0:14550", source_system=255, source_component=190)
        self.m.wait_heartbeat(timeout=30)
        print(f"PX4 SITL connected (system {self.m.target_system})", flush=True)
        self.mode, self.armed, self.alt = "?", False, 0.0
        self.rec, self.recording = [], False
        self.att = self.pos = self.ground_amsl = None
        self.texts = []
        self.lock = threading.Lock()
        threading.Thread(target=self._rx, daemon=True).start()
        for msg_id in (30, 32):      # ATTITUDE, LOCAL_POSITION_NED at 50 Hz
            self.cmd(511, msg_id, 20000)

    def _rx(self):
        last_hb = 0
        while True:
            if time.time() - last_hb > 0.5:
                self.m.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = time.time()
            msg = self.m.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            k = msg.get_type()
            if k == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system and msg.type != MAV.MAV_TYPE_GCS:
                self.mode = self.m.flightmode
                self.armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
            elif k == "ATTITUDE":
                self.att = msg
                if self.recording and self.pos is not None:
                    p = self.pos
                    self.rec.append({"t": round(time.time(), 3), "mode": self.mode,
                                     "yaw": round(math.degrees(msg.yaw), 2),
                                     "yawspeed": round(math.degrees(msg.yawspeed), 2),
                                     "pitch": round(math.degrees(msg.pitch), 2),
                                     "n": round(p.x, 3), "e": round(p.y, 3), "d": round(p.z, 3),
                                     "vn": round(p.vx, 3), "ve": round(p.vy, 3)})
            elif k == "LOCAL_POSITION_NED":
                self.pos, self.alt = msg, -msg.z
            elif k == "GLOBAL_POSITION_INT":
                self.ground_amsl = (msg.alt - msg.relative_alt) / 1000
            elif k == "STATUSTEXT":
                line = f"{time.time():.3f} {msg.text}"
                self.texts.append(line)
                print("  PX4:", msg.text, flush=True)

    def cmd(self, command, *p):
        p = list(p) + [0] * (7 - len(p))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, command, 0, *p)

    def set_param(self, name, value, int_type=True):
        t = MAV.MAV_PARAM_TYPE_INT32 if int_type else MAV.MAV_PARAM_TYPE_REAL32
        if int_type:   # PX4 sends ints bit-cast inside the float field
            import struct
            value = struct.unpack("f", struct.pack("i", int(value)))[0]
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), value, t)
        time.sleep(0.15)

    def get_param(self, name):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < 3:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg and msg.param_id == name:
                if msg.param_type == MAV.MAV_PARAM_TYPE_INT32:
                    import struct
                    return struct.unpack("i", struct.pack("f", msg.param_value))[0]
                return msg.param_value
        return None

    def set_mode(self, main, sub=0):
        self.cmd(MAV.MAV_CMD_DO_SET_MODE, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub)

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if cond():
                return True
            time.sleep(0.1)
        print(f"  (timed out waiting for {what}; mode {self.mode}, armed {self.armed}, alt {self.alt:.1f})")
        return False

    def take_off(self, alt):
        self.wait(lambda: self.ground_amsl is not None, 5, "home altitude")
        self.set_mode(AUTO, LOITER)                    # leave Offboard from the last run
        self.wait(lambda: "LOITER" in self.mode or "HOLD" in self.mode, 5, "Hold mode")
        for _ in range(5):
            self.cmd(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if self.wait(lambda: self.armed, 3, "arming"):
                break
        self.cmd(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), self.ground_amsl + alt)
        self.wait(lambda: self.alt > alt - 0.15, 25, "take-off height")
        self.wait(lambda: "LOITER" in self.mode or "HOLD" in self.mode, 10, "hold after take-off")
        time.sleep(2)

    def land(self):
        self.set_mode(AUTO, LAND)
        self.wait(lambda: not self.armed, 40, "landing and disarm")
        time.sleep(1)


def save(rows, path):
    if rows:
        with open(path, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def run(p, name):
    script, _person, duration, alt, desc = SCENARIOS[name]
    base = os.path.join(OUT, name + (f"_{a.tag}" if a.tag else ""))
    print(f"\n=== {name}: {desc}", flush=True)
    p.take_off(alt)
    extra = a.extra
    with open(base + "_pi.txt", "w") as out:
        proc = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "fake_pi.py"), "--log", base + "_pi.csv",
                                 "--tilt", str(a.tilt)] + (["--miss", str(a.miss)] if a.miss is not None else [])
                                + (["--seed", str(a.seed)] if a.seed is not None else []) + [name, "--"] + extra, stdout=out, stderr=subprocess.STDOUT)
        p.rec, p.texts, p.recording = [], [], True
        time.sleep(4)                                  # script connects and starts streaming setpoints
        print("  pilot: switching to OFFBOARD", flush=True)
        for _ in range(5):
            p.set_mode(OFFBOARD)
            if p.wait(lambda: "OFFBOARD" in p.mode, 2, "Offboard"):
                break
        t_off = time.time()
        try:
            proc.wait(timeout=duration + 15)
        except subprocess.TimeoutExpired:
            proc.terminate()
        if name in STALL_AT:
            time.sleep(6)                              # watch what PX4 does after the script quits
        p.recording = False
    print(f"  script exit code {proc.returncode}; mode now {p.mode}", flush=True)
    save(p.rec, base + "_px4.csv")
    with open(base + "_px4_text.txt", "w") as fh:
        fh.write(f"offboard_at {t_off:.3f}\n" + "\n".join(p.texts) + "\n")
    p.land()


def yaw_probe(p):
    """Command fixed yaw rates in Offboard and measure what PX4 actually does."""
    print("\n=== yaw probe", flush=True)
    for name in ("MPC_YAWRAUTO_MAX", "MC_YAWRATE_MAX", "MPC_MAN_Y_MAX", "MPC_YAWRAUTO_ACC"):
        print(f"  {name} = {p.get_param(name)}", flush=True)
    p.take_off(2.0)
    rows = []
    stop = threading.Event()
    rate = [0.0]

    def stream():
        while not stop.is_set():
            hold = p.pos
            p.m.mav.set_position_target_local_ned_send(0, p.m.target_system, p.m.target_component,
                                                       MAV.MAV_FRAME_LOCAL_NED, 0b0000_0101_1111_1000,
                                                       hold.x if hold else 0, hold.y if hold else 0, -2.0,
                                                       0, 0, 0, 0, 0, 0, 0, math.radians(rate[0]))
            time.sleep(0.05)
    hold0 = p.pos
    threading.Thread(target=stream, daemon=True).start()
    time.sleep(1)
    p.set_mode(OFFBOARD)
    p.wait(lambda: "OFFBOARD" in p.mode, 5, "Offboard")
    p.rec, p.recording = [], True
    for cmd in (45, 90, 150, 250):
        rate[0] = cmd
        t0 = time.time()
        time.sleep(4)
        speeds = [r["yawspeed"] for r in p.rec if r["t"] > t0 + 2]
        rate[0] = 0
        time.sleep(2)
        peak = max(speeds) if speeds else float("nan")
        avg = sum(speeds) / len(speeds) if speeds else float("nan")
        print(f"  commanded {cmd:4d} deg/s -> steady {avg:6.1f} deg/s (peak {peak:.1f})", flush=True)
        rows.append({"commanded": cmd, "steady": round(avg, 1), "peak": round(peak, 1)})
    p.recording = False
    save(p.rec, os.path.join(OUT, "yaw_probe_px4.csv"))
    save(rows, os.path.join(OUT, "yaw_probe_summary.csv"))
    stop.set()
    p.land()


p = Pilot()
time.sleep(1.5)
if p.armed:                                   # still flying from an interrupted run
    p.land()
# Match the drone's safety parameters (firmware/pixhawk/step1_telem2_and_safety.params)
p.set_param("COM_OF_LOSS_T", 1.0, int_type=False)
p.set_param("COM_OBL_RC_ACT", 0)          # Offboard lost -> Position mode
# SITL has no RC transmitter: don't treat that as a failure
p.set_param("NAV_RCL_ACT", 0)
p.set_param("COM_RCL_EXCEPT", 4)
p.set_param("NAV_DLL_ACT", 0)
if a.yaw_probe:
    yaw_probe(p)
for name in (a.scenarios or ([] if a.yaw_probe else list(SCENARIOS))):
    run(p, name)
print("\nDone. Logs in", OUT)
