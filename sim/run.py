#!/usr/bin/env python3
"""Kestrel simulator, one command: starts PX4 (the flight controller, simulated), the virtual
world and this repo's real flight/turret.py, flies for a while, then prints PASS/FAIL.

  python3 sim/run.py                         walk scenario, 40 s, in a window
  python3 sim/run.py lead --follow           follow mode: the drone flies after the person
  python3 sim/run.py all --time 30           every scenario in a row
  python3 sim/run.py walk --gazebo           3D Gazebo world (sim/setup_gazebo.sh once first)
  python3 sim/run.py walk --gazebo --gz-gui  ... plus Gazebo's own 3D window to look around
  python3 flight/turret.py --sim walk        the same thing, started from turret.py

Any option not listed below goes to turret.py, e.g. --follow, --follow-dist 3, --max-yaw 45,
--detect face. turret.py is run exactly as it is on disk, uncommitted edits included.
Experimental options from sim/turret_sim.py also work: --no-fire, --controller pi, --range-limit.

The window shows turret.py's view, a map and the live score; q or Esc ends the run early.
Browser viewer: http://localhost:8090. Logs: sim/logs/<scenario>-{px4,sim,turret,gazebo}.log
First time: sim/setup_mac.sh (needs internet, ~10 min).
"""
import argparse
import os
import shutil
import subprocess
import sys
import time

SIM = os.path.dirname(os.path.abspath(__file__))
VENV_PY = os.path.join(SIM, ".venv", "bin", "python")
LOGS = os.path.join(SIM, "logs")
PX4_MATCH = "px4_sitl_[a-z]*/bin/px4"

if os.name == "nt":
    # Windows: PX4's simulator only runs on Linux/macOS, so run this inside WSL2 (sim/setup_linux.sh there)
    if not shutil.which("wsl"):
        sys.exit("On Windows the simulator runs in WSL2. Install it once (PowerShell, admin):  "
                 "wsl --install -d Ubuntu-24.04   then see sim/README.md")
    repo = os.path.dirname(SIM)
    wpath = subprocess.run(["wsl", "wslpath", "-a", repo.replace("\\", "/")], capture_output=True,
                           text=True).stdout.strip()
    import shlex
    cmd = f"cd {shlex.quote(wpath)} && python3 sim/run.py " + " ".join(shlex.quote(x) for x in sys.argv[1:])
    sys.exit(subprocess.call(["wsl", "-e", "bash", "-lc", cmd]))

# run inside sim/.venv (YOLO, OpenCV, pymavlink, Gazebo bindings), whichever python3 started us
if os.path.realpath(sys.prefix) != os.path.realpath(os.path.join(SIM, ".venv")):
    if not os.path.exists(VENV_PY):
        sys.exit("The simulator isn't set up yet. Run once:  sim/setup_mac.sh")
    os.execv(VENV_PY, [VENV_PY, os.path.abspath(__file__), *sys.argv[1:]])

sys.path.insert(0, SIM)
from world import SCENARIOS  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("scenario", nargs="?", default="walk", choices=[*SCENARIOS, "all"],
                help="; ".join(f"{k}: {v}" for k, v in SCENARIOS.items()) + "; all: every one in a row")
ap.add_argument("--time", type=float, default=40, help="seconds of OFFBOARD to score (default 40)")
ap.add_argument("--gazebo", action="store_true", help="3D Gazebo world (the default when Gazebo is installed)")
ap.add_argument("--drawn", action="store_true", help="quick flat drawn world instead of Gazebo (no install needed)")
ap.add_argument("--gz-gui", action="store_true", help="Gazebo: also open Gazebo's own 3D window")
ap.add_argument("--no-window", action="store_true", help="no desktop window (the browser viewer still works)")
ap.add_argument("--timeout", type=float, default=150, help="give up if OFFBOARD isn't reached in this many s")
ap.add_argument("--hfov", type=float, help="camera field of view, deg (sim camera and turret.py's distance guess)")
ap.add_argument("--spray-range", type=float, help="metres the water reaches in the sim (default 7)")
ap.add_argument("--alt", type=float, help="hover height in the sim, m (default 3, or 2.5 with --follow)")
ap.add_argument("--tilt", type=float, help="camera tilted down, deg (default 15): sim camera and turret.py")
a, turret_args = ap.parse_known_args()
follow = "--follow" in turret_args
if not a.drawn:
    if shutil.which("gz"):
        a.gazebo = True
    elif a.gazebo:
        sys.exit("Gazebo isn't installed. Run once:  sim/setup_gazebo.sh   (or use --drawn)")
    else:
        print("Gazebo isn't installed (sim/setup_gazebo.sh), so using the flat drawn world.", flush=True)
if follow and a.alt is None:
    a.alt = 2.5     # lower, so people's feet stay in view up close (see turret.py --follow)


def stop_px4():
    """A PX4 still shutting down makes the next one hang at startup, so wait until it's gone."""
    subprocess.run(["pkill", "-f", PX4_MATCH], stderr=subprocess.DEVNULL)
    for _ in range(50):
        if subprocess.run(["pgrep", "-f", PX4_MATCH], stdout=subprocess.DEVNULL).returncode != 0:
            return
        time.sleep(0.1)
    subprocess.run(["pkill", "-9", "-f", PX4_MATCH], stderr=subprocess.DEVNULL)
    time.sleep(0.5)


def stop_gz():
    for pat in ("gz sim", "gz-sim"):
        subprocess.run(["pkill", "-f", pat], stderr=subprocess.DEVNULL)


def gz_world_up():
    env = dict(os.environ, GZ_IP="127.0.0.1")
    out = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, env=env).stdout
    return "/world/kestrel/set_pose_vector" in out


def run_one(scen):
    log = lambda name: open(os.path.join(LOGS, f"{scen}-{name}.log"), "w")
    tags = " ".join(t for t in ["[Gazebo]" if a.gazebo else "", " ".join(turret_args)] if t)
    print(f"=== {scen} ({a.time:.0f} s) {tags}  ->  http://localhost:8090", flush=True)
    procs = []
    stop_px4()
    try:
        if a.gazebo:
            if not shutil.which("gz"):
                sys.exit("Gazebo isn't installed. Run once:  sim/setup_gazebo.sh")
            stop_gz()
            extra = (["--hfov", str(a.hfov)] if a.hfov else []) + (["--tilt", str(a.tilt)] if a.tilt else [])
            env = dict(os.environ, GZ_GUI="1" if a.gz_gui else "0")
            procs.append(subprocess.Popen([os.path.join(SIM, "gazebo.sh"), scen, *extra], env=env,
                                          stdout=log("gazebo"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL))
            print("starting Gazebo", end="", flush=True)
            for _ in range(180):
                if gz_world_up():
                    break
                print(".", end="", flush=True)
                time.sleep(1)
            print(flush=True)
            if not gz_world_up():
                print(f"Gazebo didn't start: see sim/logs/{scen}-gazebo.log")
                return 2

        env = dict(os.environ, GAZEBO="1" if a.gazebo else "0")
        procs.append(subprocess.Popen([os.path.join(SIM, "px4.sh"), "-d"], env=env,
                                      stdout=log("px4"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL))
        t_args = list(turret_args)
        for opt in ("hfov", "tilt"):
            if getattr(a, opt) and "--" + opt not in t_args:
                t_args += ["--" + opt, str(getattr(a, opt))]
        procs.append(subprocess.Popen([VENV_PY, os.path.join(SIM, "turret_sim.py"), *t_args], cwd=SIM,
                                      stdout=log("turret"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL))

        s_args = ["--scenario", scen, "--duration", str(a.time), "--timeout", str(a.timeout)]
        s_args += [] if a.no_window else ["--window"]
        s_args += ["--gazebo"] if a.gazebo else []
        s_args += ["--follow"] if follow else []
        for opt in ("hfov", "tilt", "spray_range", "alt"):
            if getattr(a, opt) is not None:
                s_args += ["--" + opt.replace("_", "-"), str(getattr(a, opt))]
        sim = subprocess.Popen([VENV_PY, os.path.join(SIM, "simulator.py"), *s_args], cwd=SIM,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        procs.append(sim)
        turret = procs[-2]

        def watch_turret():   # turret.py crashed (bad option, import error...): stop now, not at --timeout
            if turret.wait() != 0 and sim.poll() is None:
                time.sleep(1.0)
                with open(os.path.join(LOGS, f"{scen}-turret.log")) as tl:
                    print("\nturret.py stopped with an error:\n" + "".join(tl.readlines()[-8:]), flush=True)
                sim.terminate()
        import threading
        threading.Thread(target=watch_turret, daemon=True).start()
        with log("sim") as f:
            try:
                for line in sim.stdout:
                    print(line, end="", flush=True)
                    f.write(line)
            except KeyboardInterrupt:      # Ctrl+C reaches simulator.py too: it lands and prints the score
                for line in sim.stdout:
                    print(line, end="", flush=True)
                    f.write(line)
        rc = sim.wait()
    finally:
        for p in procs:
            if p.poll() is None:
                p.terminate()
        stop_px4()
        if a.gazebo:
            stop_gz()
        for p in procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
    with open(os.path.join(LOGS, f"{scen}-turret.log")) as f:
        code = [l.rstrip() for l in f if l.startswith("Kestrel code:") or l.startswith("              ")][:2]
    print("\n".join(code))
    return rc


os.makedirs(LOGS, exist_ok=True)
if sys.platform == "darwin" and shutil.which("caffeinate"):
    # keep the Mac awake: if it sleeps mid-run, everything freezes and the score is garbage
    subprocess.Popen(["caffeinate", "-i", "-w", str(os.getpid())])
if a.scenario == "all":
    fails = sum(run_one(s) != 0 for s in SCENARIOS)
    print(f"\n{fails} scenario(s) failed")
    sys.exit(min(fails, 1))
sys.exit(run_one(a.scenario))
