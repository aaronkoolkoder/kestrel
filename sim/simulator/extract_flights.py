#!/usr/bin/env python3
"""Turn Pixhawk flight logs (.ulg) into small files the simulator can replay.

    python extract_flights.py "C:/Drone Stuff/Flight logs"      every log in a folder
    python extract_flights.py log_104.ulg                       or single logs

Writes flights/<number>.js and flights/list.js. Positions are metres from the take-off spot; the GPS
location is never copied. Logs where the drone didn't really fly are skipped. Needs numpy and pyulog.
"""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

HERE = Path(__file__).resolve().parent
OUT = HERE / "flights"
G = 9.80665
TOPICS = ["vehicle_status", "vehicle_local_position", "vehicle_attitude", "actuator_motors", "battery_status",
          "manual_control_setpoint", "sensor_combined", "trajectory_setpoint", "vehicle_land_detected"]
MODES = {0: "MANUAL", 1: "ALTITUDE", 2: "POSITION", 3: "HOLD", 4: "HOLD", 5: "RETURN", 12: "LAND", 14: "OFFBOARD",
         15: "STAB", 17: "HOLD", 18: "LAND", 10: "ACRO"}
# The PX4 settings the simulator uses, read from each log so a re-fly has the settings of that day.
SETTINGS = re.findall(r"\b((?:MC|MPC|IMU|HTE)_[A-Z0-9_]+):", (HERE / "drone.js").read_text(encoding="utf-8"))
RENAMED = {"PWM_MIN": "PWM_MAIN_MIN1", "PWM_MAX": "PWM_MAIN_MAX1", "BAT_CAPACITY": "BAT1_CAPACITY", "BAT_V_CHARGED": "BAT1_V_CHARGED",
           "BAT_V_EMPTY": "BAT1_V_EMPTY", "BAT_R_INTERNAL": "BAT1_R_INTERNAL", "COM_LOW_BAT_ACT": "COM_LOW_BAT_ACT",
           "BAT_LOW_THR": "BAT_LOW_THR", "BAT_CRIT_THR": "BAT_CRIT_THR"}


def lift(pwm, volts):
    """Newtons from one motor (measured from logs 88-100, see drone.js)."""
    x = np.maximum((pwm - 1000) / 1000 - 0.137, 0) / 0.863 * volts
    return 3.327 * (x / 6.549) ** 1.75


def euler(q):
    w, x, y, z = q.T
    return (np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
            np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))


def extract(path):
    log = ULog(str(path), TOPICS)
    data = {}
    for d in log.data_list:
        if d.multi_id == 0 or d.name not in data:
            data[d.name] = d.data
    if not all(k in data for k in ("vehicle_status", "vehicle_local_position", "vehicle_attitude", "actuator_motors")):
        return None
    st = data["vehicle_status"]
    armed = st["arming_state"] == 2
    if not armed.any():
        return None
    t0 = st["timestamp"][np.argmax(armed)] / 1e6
    off = np.where(armed)[0][-1]
    end = log.last_timestamp / 1e6
    t1 = min(st["timestamp"][off + 1] / 1e6 if off + 1 < len(armed) else end, end)

    def at(topic, fields, hz, stamp="timestamp_sample"):
        d = data[topic]
        ts = d[stamp if stamp in d else "timestamp"] / 1e6 - t0
        keep = np.concatenate([[True], np.diff(ts) > 0])
        grid = np.arange(0, t1 - t0 + 1e-6, 1 / hz)
        return [np.interp(grid, ts[keep], np.nan_to_num(np.asarray(d[f], float)[keep])) for f in fields]

    x, y, z, vx, vy, vz, az = at("vehicle_local_position", ["x", "y", "z", "vx", "vy", "vz", "az"], 10)
    height = z[:5].mean() - z
    top, dur = height.max(), t1 - t0
    P = {k: v for k, v in log.initial_parameters.items()}
    # What changed during the log counts too.
    for _, name, value in log.changed_parameters:
        P[name] = value
    pmin, pmax = P.get("PWM_MAIN_MIN1", 1100), P.get("PWM_MAIN_MAX1", 1900)
    motors = np.array(at("actuator_motors", [f"control[{i}]" for i in range(4)], 10)).clip(0, 1)
    volts, amps, left, used = at("battery_status", ["voltage_v", "current_a", "remaining", "discharged_mah"], 10, "timestamp")
    pull = lift(pmin + motors * (pmax - pmin), volts).sum(0)

    # Really flying: clearly up in the air while the motors carry the weight.
    air = (height > 0.35) & (pull > 7) & (np.hypot(vx, vy) < 25)
    q = np.array(at("vehicle_attitude", [f"q[{i}]" for i in range(4)], 20))
    roll, pitch, yaw = euler(q.T)
    # After it tips over, the Pixhawk's height and position are nonsense: that part isn't flying.
    over = np.maximum(np.abs(roll), np.abs(pitch))[::2][:len(air)] > math.radians(50)
    if over.any() and air[:np.argmax(over)].any():
        air[np.argmax(over):] = False
    if top < 0.9 or air.sum() < 15 or top > 200:
        return None
    first, last = np.argmax(air), len(air) - 1 - np.argmax(air[::-1])
    top = height[:last + 1].max()
    x0, y0 = x[max(0, first - 15)], y[max(0, first - 15)]
    tilt = np.cos(roll[::2][:len(pull)]) * np.cos(pitch[::2][:len(pull)])
    n = min(len(tilt), len(pull))
    calm = air[:n] & (np.abs(vz[:n]) < 0.5) & (np.abs(az[:n]) < 1.5) & (tilt[:n] > 0.95) & (height[:n] > 0.6)
    mass = float(np.median(pull[:n][calm] * tilt[:n][calm] / (G - np.clip(az[:n][calm], -2, 2)))) if calm.sum() > 15 else None

    sticks = at("manual_control_setpoint", ["roll", "pitch", "yaw", "throttle"], 10) if "manual_control_setpoint" in data else [np.zeros(len(x))] * 4
    modes, seen = [], None
    for t, nav in zip(st["timestamp"] / 1e6 - t0, st["nav_state"]):
        m = MODES.get(int(nav), "HOLD")
        if m != seen and t < t1 - t0:
            modes.append([round(max(0.0, float(t)), 2), m])
            seen = m
    # What the Pi was asking for (or PX4's own Return): place or speed, and turning speed, 5 times a second.
    pi = []
    if "trajectory_setpoint" in data:
        d = data["trajectory_setpoint"]
        ts = d["timestamp"] / 1e6 - t0
        for (t, m), nxt in zip(modes, modes[1:] + [[t1 - t0, ""]]):
            if m not in ("OFFBOARD", "RETURN", "LAND", "HOLD"):
                continue
            for g in np.arange(t + 0.1, nxt[0], 0.2):
                i = np.searchsorted(ts, g)
                if i >= len(ts) or abs(ts[i] - g) > 0.5:
                    continue
                num = lambda f, k, o=0.0: None if not np.isfinite(d[f][i]) else int(round((float(d[f][i]) - o) * k))
                pi.append([round(float(g), 1), num("position[0]", 100, x0), num("position[1]", 100, y0), num("position[2]", 100, z[:5].mean()),
                           num("velocity[0]", 100), num("velocity[1]", 100), num("velocity[2]", 100), num("yaw", 1000), num("yawspeed", 1000)])
    sets = {}
    for k in dict.fromkeys(SETTINGS + list(RENAMED)):
        v = P.get(RENAMED.get(k, k))
        if v is not None:
            sets[k] = round(float(v), 5)
    # Resting voltage before the motors start: how full the battery was.
    b = data["battery_status"]
    bt = b["timestamp"] / 1e6 - t0
    before = (bt < 0.3) & (b["voltage_v"] > 5)
    rest = float(np.median(b["voltage_v"][before])) if before.any() else float(volts[:3].mean())
    ints = lambda a, k: [int(v) for v in np.round(np.asarray(a) * k)]
    number = int(re.search(r"log_(\d+)", path.name).group(1)) if re.search(r"log_(\d+)", path.name) else path.stem
    ok = float(np.mean(at("vehicle_local_position", ["xy_valid"], 10)[0][first:last + 1]))
    return {
        "n": number, "seconds": round(float(dur), 1), "top": round(float(top), 1), "air": [round(first / 10, 1), round(last / 10, 1)],
        "far": round(float(np.hypot(x - x0, y - y0)[first:last + 1].max()), 1), "speed": round(float(np.hypot(vx, vy)[first:last + 1].max()), 1),
        "gps": ok > 0.7, "rest": round(rest, 2), "mass": round(mass, 3) if mass else None, "modes": modes, "set": sets, "pi": pi,
        "pos": [ints(x - x0, 100), ints(y - y0, 100), ints(height, 100)],                 # 10 Hz, cm: north, east, up
        "att": [ints(np.degrees(a), 10) for a in (roll, pitch, yaw)],                     # 20 Hz, 0.1 deg
        "mot": [ints(m, 1000) for m in motors],                                           # 10 Hz, 0-1000
        "stk": [ints(s, 1000) for s in sticks],                                           # 10 Hz: roll, pitch, yaw, throttle
        "bat": [ints(volts[::5], 100), ints(amps[::5], 10), ints(left[::5], 1000)],       # 2 Hz: 0.01 V, 0.1 A, 0.001
    }


def main(args):
    files = []
    for a in args or ["C:/Drone Stuff/Flight logs"]:
        p = Path(a)
        files += sorted(p.glob("*.ulg")) if p.is_dir() else [p]
    OUT.mkdir(exist_ok=True)
    for f in files:
        try:
            d = extract(f)
        except Exception as e:                                      # a damaged log must not stop the rest
            print(f"{f.name}: skipped ({type(e).__name__}: {e})")
            continue
        if not d:
            continue
        text = json.dumps(d, separators=(",", ":"))
        (OUT / f"{d['n']}.js").write_text(f"(globalThis.KestrelFlights=globalThis.KestrelFlights||{{}})[{json.dumps(str(d['n']))}]={text};\n", encoding="utf-8")
        used = {}
        for (t, m), nxt in zip(d["modes"], d["modes"][1:] + [[d["seconds"], ""]]):
            used[m] = used.get(m, 0) + max(0, min(nxt[0], d["air"][1]) - max(t, d["air"][0]))
        print(f"{d['n']:>4}: {d['air'][1] - d['air'][0]:5.1f} s in the air, up to {d['top']:5.1f} m, {d['far']:5.1f} m away, {d['speed']:4.1f} m/s, "
              f"battery {d['rest']:.2f} V, weight from hover {d['mass'] or 0:.2f} kg, gps {'yes' if d['gps'] else 'no'}, "
              + " ".join(f"{k} {v:.0f}s" for k, v in used.items() if v >= 1) + f", {len(text) // 1000} kB")
    have = sorted((p.stem for p in OUT.glob("*.js") if p.stem != "list"), key=lambda s: (not s.isdigit(), int(s) if s.isdigit() else 0, s))
    (OUT / "list.js").write_text(f"globalThis.KestrelFlightList={json.dumps(have)};\n", encoding="utf-8")


if __name__ == "__main__":
    main(sys.argv[1:])
