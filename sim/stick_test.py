#!/usr/bin/env python3
"""Flies the real turret.py / face_follow.py in PX4 SITL with a simulated transmitter, and checks
that the throttle changes the height without leaving Offboard while the other sticks take over.

Start PX4 first (its built-in simulator, no Gazebo; -i 1 for a second one alongside):
  cd ~/PX4-Autopilot/build/px4_sitl_default && mkdir -p /tmp/sticks0
  PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx bin/px4 -d -i 0 -w /tmp/sticks0 $PWD/etc &
Then:
  python3 sim/stick_test.py turret            # or: follow --instance 1
  python3 sim/stick_test.py turret --px4-override      # PX4 cancels on any stick (the old setting)
  python3 sim/stick_test.py hold              # follow holds its height although the drone tends to sink
  python3 sim/stick_test.py face              # follow keeps 0.5 m above the face (walks, crouches)
"""
import argparse
import glob
import math
import os
import shutil
import subprocess
import sys
import threading
import time

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
MAV = mavutil.mavlink
UP, MIDDLE = 1000, 1500                                  # SwC: Position / Offboard

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("script", choices=["turret", "follow", "hold", "face"])
ap.add_argument("--instance", type=int, default=0)
ap.add_argument("--px4-override", action="store_true")
ap.add_argument("--miss", type=float, default=0.03, help="share of frames where the face isn't found")
a = ap.parse_args()

m = mavutil.mavlink_connection(f"udpout:127.0.0.1:{18570 + a.instance}", source_system=255, source_component=190)
rc = [1500, 1500, 1000, 1500, UP, 1000, 1000, 1000]      # roll, pitch, throttle, yaw, SwC, ...
px = {"mode": "?", "armed": False, "pos": None}
target = a.instance + 1
failed = []
T0 = time.time()


def rx():
    while True:
        msg = m.recv_match(type=["HEARTBEAT", "LOCAL_POSITION_NED", "STATUSTEXT"], blocking=True, timeout=0.2)
        if msg is None or msg.get_srcSystem() != target:
            continue
        if msg.get_type() == "HEARTBEAT" and msg.get_srcComponent() == 1:
            px["mode"], px["armed"] = mavutil.mode_string_v10(msg), bool(msg.base_mode & 128)
        elif msg.get_type() == "LOCAL_POSITION_NED":
            px["pos"] = msg
        elif msg.get_type() == "STATUSTEXT":
            print(f"    {time.time() - T0:5.1f} PX4: {msg.text.strip()}", flush=True)


def tx():
    n = 0
    now = list(rc)
    while True:
        for i in range(4):               # sticks move like a thumb does, full travel in 0.6 s
            now[i] += max(-67, min(67, rc[i] - now[i]))
        now[4:] = rc[4:]
        m.mav.rc_channels_override_send(target, 1, *now)
        if n % 25 == 0:
            m.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        n += 1
        time.sleep(0.04)


def cmd(command, *p):
    m.mav.command_long_send(target, 1, command, 0, *(list(p) + [0] * (7 - len(p))))


def param(name, value):
    import struct
    if isinstance(value, int):
        value, kind = struct.unpack("f", struct.pack("i", value))[0], MAV.MAV_PARAM_TYPE_INT32
    else:
        kind = MAV.MAV_PARAM_TYPE_REAL32
    for _ in range(2):
        m.mav.param_set_send(target, 1, name.encode(), value, kind)
        time.sleep(0.05)


def height():
    return -px["pos"].z


def wait(cond, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return time.time() - t0
        time.sleep(0.02)
    return None


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}", flush=True)
    if not ok:
        failed.append(what)


threading.Thread(target=rx, daemon=True).start()
threading.Thread(target=tx, daemon=True).start()
if wait(lambda: px["pos"] is not None, 30) is None:
    raise SystemExit("No PX4.")
for i in range(1, 9):
    for name, v in (("MIN", 1000.0), ("MAX", 2000.0), ("TRIM", 1000.0 if i == 3 else 1500.0)):
        param(f"RC{i}_{name}", v)
for name, v in (("RC_MAP_ROLL", 1), ("RC_MAP_PITCH", 2), ("RC_MAP_THROTTLE", 3), ("RC_MAP_YAW", 4), ("RC_CHAN_CNT", 8),
                ("RC_MAP_FLTMODE", 5), ("COM_RC_IN_MODE", 3), ("COM_FLTMODE1", 2), ("COM_FLTMODE4", 7),
                ("COM_FLTMODE6", 7), ("COM_OF_LOSS_T", 1.0), ("COM_OBL_RC_ACT", 0), ("NAV_DLL_ACT", 0),
                ("MAN_OVERRIDE_SPD", 1.0 if a.px4_override else -1.0)):
    param(name, v)
rc[4] = MIDDLE
time.sleep(0.5)
rc[4] = UP
if wait(lambda: cmd(400, 1) or time.sleep(1) or px["armed"], 90) is None:
    raise SystemExit("Could not arm.")
ground = height()
heights = a.script in ("hold", "face")
name = "follow_height" if heights else a.script + "_sticks"
os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
log = os.path.join(HERE, "out", f"{name}{a.instance}")
shutil.rmtree(log + "_snapshots", ignore_errors=True)
pi = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "fake_pi.py"), "--log", log + "_pi.csv", "--miss", str(a.miss)]
                      + (["--drift", "0.05", "--tilt", "11"] if heights else []) + [name, "--",
                       "--device", f"udpin:0.0.0.0:{14540 + a.instance}", "--snapshots", log + "_snapshots"]
                      + (["--distance", "2.5", "--max-fwd", "1.5", "--max-back", "0.3", "--max-yaw", "60",   # as follow.service
                          "--fwd-gain", "2", "--fwd-i", "0.5", "--fwd-d", "1", "--fire", "--fake-pump"]
                         if a.script != "turret" else [])
                      + (["--height", a.script] if heights else []),
                      stdout=open(log + "_pi.txt", "w"), stderr=subprocess.STDOUT)


def pictures():
    return sorted(os.path.relpath(f, log + "_snapshots") for f in glob.glob(log + "_snapshots/*/*.jpg"))


def sprays():
    """(times the pump went on, True while it runs), from what the script printed."""
    with open(log + "_pi.txt") as f:
        text = f.read()
    return text.count("PUMP ON"), text.count("PUMP ON") > text.count("PUMP OFF")


try:
    rc[2] = 1750                                         # take off like the pilot does
    wait(lambda: height() - ground > 1.8, 20)
    time.sleep(1)
    check(sprays()[0] == 0, "no spraying in Position mode, although the face is centred or near it")
    print("  SwC to the middle with the throttle still up", flush=True)
    rc[4] = MIDDLE
    check(wait(lambda: px["mode"] == "OFFBOARD", 3), "Offboard starts")
    time.sleep(3)
    h0 = height()
    time.sleep(3)
    check(abs(height() - h0) < 0.2 and px["mode"] == "OFFBOARD",
          f"throttle left up at the switch: holds its height ({height() - h0:+.2f} m in 3 s)")
    rc[2] = 1500
    if heights:
        t0 = time.time() - 6                             # when the simulated person started
        track = []

        def watch(until):
            while time.time() - t0 < until:
                track.append((time.time() - t0, height() - ground))
                time.sleep(0.05)

        def span(t_from, t_to):
            h = [x for t, x in track if t_from <= t <= t_to]
            return min(h), max(h)

        want = (lambda f: max(1.5, f + 0.5)) if a.script == "face" else (lambda f, h=height() - ground: h)
        watch(43)
        for what, t1, t2, face in (("standing still", 10, 14, 1.6), ("walking away", 15, 25, 1.6),
                                   ("crouching", 31, 35, 1.0), ("standing up again", 40, 43, 1.6)):
            low, high = span(t1, t2)
            check(abs(low - want(face)) < 0.25 and abs(high - want(face)) < 0.25,
                  f"{what}: {low:.2f} to {high:.2f} m up, wanted {want(face):.2f}")
        rc[2] = 1850
        watch(45)
        rc[2] = 1500
        watch(54)
        low, high = span(48, 54)
        check(low > want(1.6) + 0.5 and high - low < 0.25, f"after the throttle: keeps the new height, {low:.2f} to {high:.2f} m")
        check(px["mode"] == "OFFBOARD", "still in Offboard")
        print(f"{a.script}: {'FAILED: ' + '; '.join(failed) if failed else 'all passed'}", flush=True)
        sys.exit(bool(failed))
    time.sleep(1)
    h0 = height()
    rc[2], rc[3] = 1850, 1600
    time.sleep(2)
    h1 = height()
    rc[2], rc[3] = 1500, 1500
    time.sleep(1.5)
    h2 = height()
    time.sleep(2)
    check(h1 - h0 > 0.6 and px["mode"] == "OFFBOARD", f"throttle up 2 s: climbs {h1 - h0:.2f} m, {px['mode']}")
    check(abs(h2 - h1) < 0.4 and abs(height() - h2) < 0.15,
          f"throttle back to the middle: stops ({h2 - h1:+.2f} m), then holds ({height() - h2:+.2f} m)")
    rc[2] = 1000
    low, end = 99, time.time() + 7
    while time.time() < end:
        low = min(low, height() - ground)
        time.sleep(0.05)
    check(0.7 < low < 1.2 and px["mode"] == "OFFBOARD", f"throttle fully down 7 s: stops {low:.2f} m up, {px['mode']}")
    rc[2] = 1500
    time.sleep(1)
    rc[0] = 1720
    took = wait(lambda: px["mode"] == "POSCTL", 4)
    rc[0] = 1500
    check(took is not None and took < 1.6, f"tilt stick: Position mode seen after {took or 99:.2f} s (reported once a second)")
    time.sleep(4)
    check(px["mode"] == "POSCTL", "the pilot keeps control")
    n, running = sprays()
    time.sleep(2)
    check(n > 0 and not running and sprays() == (n, False), f"sprayed {n} times in control, not once the pilot took over")
    rc[4] = UP
    time.sleep(1.5)
    rc[4] = MIDDLE
    check(wait(lambda: px["mode"] == "OFFBOARD", 3), "SwC up and back: Offboard again")
    time.sleep(2)
    rc[4] = UP
    check(wait(lambda: px["mode"] == "POSCTL", 1.6), "SwC up: Position mode")
    time.sleep(1.5)
    saved = pictures()
    time.sleep(3)
    check(len(saved) >= 10 and len(pictures()) == len(saved),
          f"{len(saved)} pictures saved in control, none after it: {os.path.dirname(saved[0]) if saved else '-'}")
finally:
    pi.terminate()
    cmd(MAV.MAV_CMD_NAV_LAND)
    rc[2] = 1300
    wait(lambda: not px["armed"], 15)
print(f"{a.script}: {'FAILED: ' + '; '.join(failed) if failed else 'all passed'}", flush=True)
sys.exit(bool(failed))
