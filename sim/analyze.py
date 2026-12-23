#!/usr/bin/env python3
"""Summarise and plot the logs from sim/run_sim.py:  python3 sim/analyze.py
Writes sim/out/summary.txt and sim/out/*.png."""
import csv
import glob
import math
import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from scenarios import SCENARIOS, STALL_AT  # noqa: E402

OUT = os.path.join(HERE, "out")
TOL = 0.05
TAGS = ("old", "p45", "nowin", "new")
LABEL = {"old": "old: image steering, 30 deg/s", "p45": "image steering, 45 deg/s",
         "nowin": "heading tracker, no close-up window", "new": "new: heading tracker + close-up window"}
COLOR = {"old": "tab:orange", "p45": "tab:green", "nowin": "tab:purple", "new": "tab:blue"}


def load(path):
    if not os.path.isfile(path):
        return []
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    for r in rows:
        for k, v in r.items():
            try:
                r[k] = float(v)
            except (TypeError, ValueError):
                pass
    return rows


def num(v):
    return isinstance(v, float)


def runs():
    for pi in sorted(glob.glob(os.path.join(OUT, "*_pi.csv"))):
        base = pi[:-7]
        name = os.path.basename(base)
        tag = ""
        if name not in SCENARIOS:
            name, tag = name.rsplit("_", 1)
        yield name, tag, base


def offboard_time(base):
    with open(base + "_px4_text.txt") as fh:
        return float(fh.readline().split()[1])


def analyse(name, tag, base):
    script = SCENARIOS[name][0]
    pi, px = load(base + "_pi.csv"), load(base + "_px4.csv")
    t0 = next((r["t"] - r["t_scn"] for r in pi if num(r["t_scn"])), offboard_time(base))
    for r in pi:
        r["ts"] = r["t"] - t0
    for r in px:
        r["ts"] = r["t"] - t0
    run = [r for r in pi if r["in_ctrl"] == 1 and r["ts"] >= 0]
    res = {"name": name, "tag": tag or "new", "script": script, "pi": pi, "px": px, "t0": t0}
    if not run:
        return res
    vis = [r for r in run if num(r["true_off"]) and abs(r["true_off"]) <= 1 and r["ts"] >= 1.0]
    after1 = [r for r in run if r["ts"] >= 1.0]
    res["seen_pct"] = 100 * sum(r["detected"] for r in after1) / max(1, len(after1))
    if vis:
        offs = sorted(abs(r["true_off"]) for r in vis)
        res["mean_off"] = sum(offs) / len(offs)
        res["p95_off"] = offs[int(0.95 * (len(offs) - 1))]
        res["on_target_pct"] = 100 * sum(o <= TOL for o in offs) / len(after1)
        res["mean_err_deg"] = sum(abs(r["true_bearing"]) for r in vis) / len(vis)
    off_ctrl = [r for r in px if "OFFBOARD" in str(r["mode"])]
    if off_ctrl:
        res["max_yawspeed"] = max(abs(r["yawspeed"]) for r in off_ctrl)
    txt = open(base + "_pi.txt").read()
    m = re.search(r"Sprayed: ([\d.]+)", txt)
    res["sprayed"] = float(m.group(1)) if m else None
    if script == "turret" and off_ctrl:
        n0, e0 = off_ctrl[0]["n"], off_ctrl[0]["e"]
        res["drift"] = max(math.hypot(r["n"] - n0, r["e"] - e0) for r in off_ctrl)
    if script == "follow":
        d = [r["dist"] for r in run if num(r["dist"]) and r["ts"] >= 1.0]
        res["dist_mean"], res["dist_max"] = sum(d) / len(d), max(d)
        res["dist_end"] = d[-1]
    if name == "turret_side_step":
        res["settle"] = settle_times(run)
    res["range"] = tracked_range(run)
    dd = [r["dist"] for r in run if num(r["dist"])]
    if dd:
        res.setdefault("dist_max", max(dd))
    if name in STALL_AT:
        res.update(stall_stats(name, px, run))
    return res


def tracked_range(run, gap=1.0):
    """Distance to the face when it was last seen before the first loss longer than `gap` s
    (None if it never lost it)."""
    last = None
    for r in run:
        if r["detected"] == 1:
            last = r
        elif last is not None and r["ts"] - last["ts"] > gap:
            return last["dist"]
    return None


def settle_times(run):
    """Time to get within TOL and stay there 0.5 s, after each jump at t=4 and t=10."""
    out = []
    for tj in (4.0, 10.0):
        seg = [r for r in run if tj <= r["ts"] < tj + 6 and num(r["true_off"])]
        early = [r for r in seg if r["ts"] > tj + 0.3]
        first_sign = math.copysign(1, early[0]["true_off"]) if early else 1
        jump = max(abs(r["true_off"]) for r in seg) if seg else 1
        overshoot = max([-first_sign * r["true_off"] for r in seg] + [0]) / jump   # fraction of the jump
        t_set = None
        for i, r in enumerate(seg):
            if all(abs(q["true_off"]) <= TOL for q in seg[i:] if q["ts"] < r["ts"] + 0.5):
                t_set = r["ts"] - tj
                break
        out.append((t_set, overshoot))
    return out


def stall_stats(name, px, run):
    t_stall = STALL_AT[name]
    last_cmd = max(r["ts"] for r in run)
    fs = next((r for r in px if r["ts"] > t_stall and "OFFBOARD" not in str(r["mode"])), None)
    at = min(px, key=lambda r: abs(r["ts"] - t_stall))
    res = {"stall_at": t_stall, "last_cmd": last_cmd}
    if fs:
        res["failsafe_after"] = fs["ts"] - t_stall
        res["failsafe_mode"] = fs["mode"]
        res["drift_to_failsafe"] = math.hypot(fs["n"] - at["n"], fs["e"] - at["e"])
        end = px[-1]
        res["drift_total"] = math.hypot(end["n"] - at["n"], end["e"] - at["e"])
        res["mode_end"] = end["mode"]
    return res


def fmt(v, f="{:.2f}"):
    return "-" if v is None else f.format(v)


def plot_turret(res, ax_off, ax_yaw, label, color):
    pi, px = res["pi"], res["px"]
    t = [r["ts"] for r in pi if num(r["true_off"])]
    ax_off.plot(t, [r["true_off"] for r in pi if num(r["true_off"])], lw=1.2, color=color, label=f"{label}")
    ax_off.axhspan(-TOL, TOL, color="green", alpha=0.12)
    ax_off.axhline(1, color="grey", ls=":", lw=0.8)
    ax_off.axhline(-1, color="grey", ls=":", lw=0.8)
    ax_yaw.plot([r["ts"] for r in px], [r["yawspeed"] for r in px], lw=1.2, color=color, label=f"{label}")


def main():
    results = [analyse(*r) for r in runs()]
    by = {(r["name"], r["tag"]): r for r in results}
    lines = []
    lines.append("TURRET (holds position, turns)                    seen%  on-target%  mean|off|  mean err deg  max yaw  drift m  sprayed s")
    for name in SCENARIOS:
        if SCENARIOS[name][0] != "turret" or name in STALL_AT:
            continue
        for tag in TAGS:
            r = by.get((name, tag))
            if not r or "seen_pct" not in r:
                continue
            lines.append(f"  {name:<22} {tag:<4} {r['seen_pct']:5.0f}  {fmt(r.get('on_target_pct'), '{:9.0f}')}"
                         f"  {fmt(r.get('mean_off'), '{:9.3f}')}  {fmt(r.get('mean_err_deg'), '{:12.1f}')}"
                         f"  {fmt(r.get('max_yawspeed'), '{:7.0f}')}  {fmt(r.get('drift'), '{:7.2f}')}  {r.get('sprayed')}")
            if name == "turret_side_step":
                for (ts, ov), tj in zip(r["settle"], (4, 10)):
                    lines.append(f"      jump at {tj:>2} s: centred and steady after {fmt(ts)} s, overshoot {100 * ov:.0f}% of the jump")
    lines.append("")
    lines.append("FOLLOW (turns + flies)                            seen%  mean err deg  dist mean  dist max  dist end  max yaw")
    for name in SCENARIOS:
        if SCENARIOS[name][0] != "follow" or name in STALL_AT:
            continue
        for tag in TAGS:
            r = by.get((name, tag))
            if not r or "seen_pct" not in r:
                continue
            lines.append(f"  {name:<22} {tag:<4} {r['seen_pct']:5.0f}  {fmt(r.get('mean_err_deg'), '{:12.1f}')}"
                         f"  {r['dist_mean']:9.2f}  {r['dist_max']:8.2f}  {r['dist_end']:8.2f}  {fmt(r.get('max_yawspeed'), '{:7.0f}')}")
    lines.append("")
    lines.append("RANGE: distance when the face was last seen before losing it for > 1 s ('kept' = never lost)")
    for name in ("turret_walk_away", "follow_jog_away", "follow_brisk_walk", "follow_walk_away"):
        for tag in TAGS:
            r = by.get((name, tag))
            if r and "seen_pct" in r:
                rg = r.get("range")
                lines.append(f"  {name:<22} {tag:<6} seen {r['seen_pct']:3.0f}%  "
                             + (f"lost at {rg:.1f} m" if rg else "kept it the whole run")
                             + (f"; max distance {r['dist_max']:.1f} m" if "dist_max" in r else ""))
    lines.append("")
    lines.append("CAMERA STALL")
    for name, tag in ((n, t) for n in STALL_AT for t in ("p45", "new")):
        r = by.get((name, tag))
        if not r:
            continue
        lines.append(f"  {name} [{tag}]: stall at {r['stall_at']:.0f} s, last setpoint {r['last_cmd'] - r['stall_at']:+.2f} s after it, "
                     f"PX4 left Offboard {fmt(r.get('failsafe_after'))} s after the stall -> {r.get('failsafe_mode')}; "
                     f"moved {fmt(r.get('drift_to_failsafe'))} m before that, {fmt(r.get('drift_total'))} m in total; "
                     f"ended in {r.get('mode_end')}")
    text = "\n".join(lines)
    open(os.path.join(OUT, "summary.txt"), "w").write(text + "\n")
    print(text)

    # ---- figure 1: turret scenarios, new vs old ----
    tur = [n for n in SCENARIOS if SCENARIOS[n][0] == "turret" and n not in STALL_AT]
    fig, axs = plt.subplots(len(tur), 2, figsize=(15, 3.1 * len(tur)), squeeze=False)
    for i, name in enumerate(tur):
        for tag in TAGS:
            r = by.get((name, tag))
            if r and r["pi"]:
                plot_turret(r, axs[i][0], axs[i][1], LABEL[tag], COLOR[tag])
        axs[i][0].set_title(f"{name}: {SCENARIOS[name][4]}", fontsize=9, loc="left")
        axs[i][0].set_ylabel("face offset\n(-1 left edge, +1 right)")
        axs[i][0].set_ylim(-1.3, 1.3)
        axs[i][1].set_ylabel("yaw rate deg/s")
        axs[i][1].set_title("how fast the drone actually turned (PX4)", fontsize=9, loc="left")
        for ax in axs[i]:
            ax.set_xlim(-1, SCENARIOS[name][2])
            ax.grid(alpha=0.3)
            ax.legend(fontsize=7, loc="upper right")
    axs[-1][0].set_xlabel("seconds since Offboard")
    axs[-1][1].set_xlabel("seconds since Offboard")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "turret.png"), dpi=90)

    # ---- figure 2: follow scenarios (top-down path + distance) ----
    fol = [n for n in SCENARIOS if SCENARIOS[n][0] == "follow" and n not in STALL_AT]
    fig, axs = plt.subplots(len(fol), 2, figsize=(15, 4 * len(fol)), squeeze=False)
    for i, name in enumerate(fol):
        person = SCENARIOS[name][1]
        for tag, col in ((t, COLOR[t]) for t in TAGS):
            r = by.get((name, tag))
            if not r or not r["px"]:
                continue
            px = [q for q in r["px"] if q["ts"] >= 0 and "OFFBOARD" in str(q["mode"])]
            if not px:
                continue
            n0, e0 = px[0]["n"], px[0]["e"]
            yaw0 = math.radians(px[0]["yaw"])
            c, s = math.cos(yaw0), math.sin(yaw0)
            xs = [c * (q["n"] - n0) + s * (q["e"] - e0) for q in px]
            ys = [-s * (q["n"] - n0) + c * (q["e"] - e0) for q in px]
            lab = LABEL[tag]
            axs[i][0].plot(ys, xs, color=col, lw=1.5, label=f"drone ({lab})")
            run = [q for q in r["pi"] if q["in_ctrl"] == 1 and num(q["dist"])]
            axs[i][1].plot([q["ts"] for q in run], [q["dist"] for q in run], color=col, label=f"distance ({lab})")
            lost = [q["ts"] for q in run if q["detected"] == 0 and q["ts"] > 0.5]
            axs[i][1].plot(lost, [0.2] * len(lost), "|", color=col, ms=8, label=f"face not seen ({lab})")
        pts = [person(t / 10) for t in range(0, SCENARIOS[name][2] * 10)]
        axs[i][0].plot([p[1] for p in pts], [p[0] for p in pts], "k--", lw=1, label="person")
        axs[i][0].set_aspect("equal", adjustable="datalim")
        axs[i][0].set_xlim(-4, 9)
        axs[i][0].set_xlabel("metres right")
        axs[i][0].set_ylabel("metres forward")
        axs[i][0].set_title(f"{name}: {SCENARIOS[name][4]}", fontsize=9, loc="left")
        axs[i][1].axhline(2.0, color="green", ls=":", label="target distance (new: 2 m)")
        axs[i][1].axhline(1.3, color="grey", ls=":", label="target distance (old: face 12% of width)")
        axs[i][1].axhline(5.0, color="red", ls=":", label="face too small to detect")
        axs[i][1].set_ylabel("distance to face, m")
        axs[i][1].set_xlabel("seconds since Offboard")
        for ax in axs[i]:
            ax.grid(alpha=0.3)
            ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "follow.png"), dpi=90)

    # ---- figure 3: camera stall ----
    st = [(n, t) for n in STALL_AT for t in ("p45", "new") if (n, t) in by]
    if st:
        fig, axs = plt.subplots(len(st), 1, figsize=(12, 3.4 * len(st)), squeeze=False)
        for i, (name, tag) in enumerate(st):
            r = by[(name, tag)]
            px = r["px"]
            at = min(px, key=lambda q: abs(q["ts"] - STALL_AT[name]))
            ax = axs[i][0]
            ax.plot([q["ts"] for q in px], [math.hypot(q["n"] - at["n"], q["e"] - at["e"]) for q in px],
                    label="distance from where the camera stalled, m")
            ax.plot([q["ts"] for q in px], [math.hypot(q["vn"], q["ve"]) for q in px], label="speed, m/s")
            ax.axvline(STALL_AT[name], color="red", ls="--", label="camera stalls")
            ax.axvline(r["last_cmd"], color="purple", ls=":", label="script sends its last setpoint")
            modes, prev = [], None
            for q in px:
                if q["mode"] != prev:
                    modes.append((q["ts"], q["mode"]))
                    prev = q["mode"]
            for tm, md in modes:
                ax.axvline(tm, color="grey", lw=0.6)
                ax.text(tm, ax.get_ylim()[1] if False else 0.02, f" {md}", rotation=90, fontsize=7,
                        transform=ax.get_xaxis_transform(), va="bottom")
            ax.set_title(f"{name} ({'before' if tag == 'p45' else 'after'} the keep-alive): {SCENARIOS[name][4]}",
                         fontsize=9, loc="left")
            ax.set_xlabel("seconds since Offboard")
            ax.grid(alpha=0.3)
            ax.legend(fontsize=7, loc="upper left")
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, "stall.png"), dpi=90)


main()
