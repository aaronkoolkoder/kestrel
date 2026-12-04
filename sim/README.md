# Kestrel simulator

Test turret mode and follow mode on a laptop, with no drone, Pi or camera plugged in. It runs this repo's real `flight/turret.py`, exactly as it is on disk (uncommitted edits included), flying a simulated PX4 drone in a 3D Gazebo world (sunlight, trees, 3D people) and feeding it the drone camera's view.

```bash
sim/setup_mac.sh && sim/setup_gazebo.sh         # once on a Mac (~20 min). Linux / Windows: see below
python3 flight/turret.py --sim walk             # turret mode in the sim, 40 s, prints PASS/FAIL
python3 flight/turret.py --sim lead --follow    # follow mode: the drone flies after the person
python3 flight/turret.py --sim lead --follow --gz-gui   # also open Gazebo's 3D window to look around
```

`turret.py` runs at **Raspberry Pi 4 speed** in the sim (YOLO slowed to ~120 ms a frame, like NCNN at 320 px on a Pi 4), so a PASS here means the Pi can keep up. `--laptop-speed` turns that off.

## Windows (WSL2) and Linux

PX4's simulator doesn't run natively on Windows, so on Windows it runs in WSL2 (Ubuntu inside Windows 11, which shows Linux windows on the Windows desktop).

```powershell
wsl --install -d Ubuntu-24.04        # once, PowerShell as admin, then restart
```
Then in the Ubuntu terminal (on plain Ubuntu 22.04/24.04, start here):
```bash
git clone https://github.com/aaronkoolkoder/kestrel.git ~/kestrel   # inside WSL, not /mnt/c (much faster)
~/kestrel/sim/setup_linux.sh         # once, ~20 min: PX4, Gazebo Harmonic, Python packages
cd ~/kestrel && python3 flight/turret.py --sim walk
```
From a Windows terminal, `python flight\turret.py --sim walk` in a Windows checkout hands over to WSL by itself (it runs `sim/run.py` inside WSL on the same folder; set up that folder with `setup_linux.sh` first). **Not tested on Windows or Linux yet**; it has only been run on a Mac. If Gazebo's rendering fails under WSL, `--drawn` uses the flat world.

`flight/turret.py --sim SCENARIO` hands over to `sim/run.py`, which starts everything and runs `turret.py` with every other option you gave it. `python3 sim/run.py ...` does the same thing.

A window opens while it runs. It shows turret.py's own view (boxes, crosshair, status), a top-down map and the live score. Press **q** or **Esc** to end the run early, or add `--no-window`. The same view is at **http://localhost:8090** in a browser.

```
 PX4 SITL (simulated Pixhawk)  <--MAVLink 14540-->  simulator.py  <--MAVLink 14541-->  turret_sim.py
   real PX4 v1.16 firmware,                          |  bridge: forwards everything       flight/turret.py, unchanged:
   SIH physics (or Gazebo)                           |  virtual pilot: arm, take off,     YOLO, target lock, aiming,
                                                     |    hover, switch to OFFBOARD       following, fire rule
                                                     |  virtual world + camera  --frame.jpg-->
                                                     |  spray check  <--/fire (simulated pump)--
                                                     +-> window / viewer http://localhost:8090
```

## Options

```bash
python3 sim/run.py walk                      # scenario (default walk)
python3 sim/run.py all --time 30             # every scenario in a row, 30 s each
python3 sim/run.py lead --follow --follow-dist 3 --max-speed 1   # any turret.py option goes through
python3 sim/run.py walk --drawn              # quick flat world instead of Gazebo (nothing to install)
python3 sim/run.py walk --hfov 102           # Camera Module 3 Wide (sim camera + turret's distance guess)
python3 sim/run.py walk --spray-range 5      # how far the water reaches (default 7 m)
python3 sim/run.py walk --alt 2.5            # hover height (default 3 m, 2.5 m with --follow)
python3 sim/run.py walk --tilt 5             # camera tilted down, deg (default 15; sim camera + turret.py)
```

Logs go to `sim/logs/<scenario>-{px4,sim,turret,gazebo}.log`.

## Scenarios

| Scenario | What happens | What it tests |
|---|---|---|
| `static` | One person stands 6 m away (in spray range), 15 deg right | Turns onto a target and fires |
| `walk` (default) | One person 10 m away paces left and right, +-35 deg | Steady tracking |
| `two` | A stands at 9 m. B walks in from 16 m to 6 m | Switches to the nearer person without twitching |
| `cross` | Two people walk across in opposite directions | Losing a target and picking up another |
| `orbit` | One person walks a full circle at 10 m | Continuous turning, hard mode |
| `lead` | One person starts 9 m away and walks a loop up to 17 m out, pausing at corners | Follow mode: out of spray range unless the drone follows |

**PASS** means the person being aimed at (the nearest in view, or anyone about as near) stays within 5 deg of the camera centre at least 85% of the time. With `--follow` they must also be within spray range at least 60% of the time. The first 5 s in Offboard don't count. The summary also reports bursts fired and hits, and with `--follow` how far the drone kept from the person.

## Follow mode

`turret.py --follow` mostly just turns. It flies only when the person is about to leave a 4–6 m comfort band, then glides back to about 5 m and stops: ramped speed (1 m/s²), early braking, no lurching. Each lurch tilts the drone and shakes the camera, which is what made the first version look jittery. It guesses distance from the height of the person's box, flies straight toward where they are, holds its height, and never goes more than 15 m (`--leash`) from where Offboard started. When feet leave the bottom of the image the box-height guess is useless, so it uses the drone's height and the camera tilt to know they're close, and eases back. The sim follows at 2.5 m with the camera tilted 15° down (the recommended mount).

The summary's **Smoothness** line measures shakiness: yaw wobble (deg/s of turn-rate jitter), how often it started flying, and RMS acceleration. For comparison, the first follow version averaged ~1.4 m/s² RMS; this one 0.3–0.55.

## Aiming with prediction

`turret.py` uses the person's momentum (`vision/aim.py`, `YawTracker` and `RangeTracker`), all cheap enough for a Pi:
- **Feed-forward:** it measures how fast the person is moving around the drone and turns at that rate, so it doesn't trail someone walking (`--yaw-ff`, 0 = off).
- **Lead:** it aims and fires where the person will be 0.2 s from now, the camera + YOLO + Pixhawk delay (`--lead`).
- **Follow:** it measures whether the person walks toward or away from it (using the Pixhawk's real velocity) and matches their speed, starting early when they're about to walk out of range.
- **Smooth turning:** the turn rate changes at most 120 deg/s² and ignores box jitter under 2 deg/s.

## Gazebo (3D world)

Gazebo is the default whenever it's installed. The drone is PX4's x500 flying in Gazebo's physics, carrying a camera set up like the OV5647 (54 deg, 640x480, tilted 15 deg down). `--drawn` swaps in a flat OpenCV-drawn world instead: quicker, nothing to install, but cartoonish.

The first run downloads the tree and people models (internet needed once, then cached).

Known quirks:
- **People slide instead of walking.** Gazebo's animated actors can't be moved from outside, so they are posed 3D models (mid-stride for walkers, standing otherwise).
- **PX4's heading reads ~15-20 deg off** in Gazebo. Gazebo Harmonic's magnetometer reports in a mirrored frame ([gz-sim #2460](https://github.com/gazebosim/gz-sim/pull/2460)). Turning isn't affected (turret.py sends turn rates) and the score uses Gazebo's true heading. In follow mode the drone flies a little off to one side of the person because of it. The real drone doesn't have this.
- **Mac only so far.** `setup_gazebo.sh` uses Homebrew. On Ubuntu/WSL2, Gazebo Harmonic comes from apt (`gz-harmonic`); the rest should work but hasn't been tried.

## Running the parts yourself

```bash
sim/px4.sh                                        # 1. PX4; you get the pxh> shell (try: commander status)
sim/.venv/bin/python sim/simulator.py --scenario two --window   # 2. world, camera, virtual pilot
sim/.venv/bin/python sim/turret_sim.py --follow   # 3. flight/turret.py (any turret.py option works)
```

- `simulator.py --no-pilot` skips the virtual pilot. Fly it yourself from QGroundControl (udp 14550): take off, then switch to Offboard.
- `simulator.py --people-dir photos/` uses cutout photos (PNG, transparent background) instead of drawn people.
- Any PX4 SITL works in place of `sim/px4.sh`, e.g. Ryan's `make px4_sitl gz_x500` on Linux/WSL2. The simulator only needs PX4's MAVLink on udp 14540.

## Trying fixes before changing the flight code

`turret_sim.py` can swap in experimental versions of the aiming logic, so an idea can be proven here first:

| Option | What it does |
|---|---|
| `--controller pi` | P+I yaw controller (`sim/controllers.py`) in place of `aim.yaw_rate_deg`. The P-only controller trails a walking person by a few degrees; the I term learns their walking rate and closes the gap. Tune with `--ki` (25) and `--leak` (0.3). |
| `--range-limit` | Fires only at people within the sim's `--spray-range` (sets turret.py's `--min-height` to match). |
| `--no-fire` | Track only, never fire. |

```bash
sim/compare.sh                           # turret.py as-is vs. --controller pi --range-limit, every scenario
NEW="--follow" sim/compare.sh 40 lead    # turret only vs. following
```

Once a fix wins, move it into `vision/aim.py` and add a test in `tests/test_aim.py`.

## What this does and doesn't test

**Tested:** the real `turret.py` (detection, target lock, aiming, following, fire rule), the MAVLink setpoints and how PX4 responds to them, the Offboard handover, and what happens when someone leaves the frame.

**Not tested:** real camera images (Gazebo is closer but still rendered); wind and vibration (SIH has none); the water and pump; the Pi's speed (a Mac runs YOLO much faster than a Pi 4); RC failsafes (the sim turns RC off).

## Files

| File | What it does |
|---|---|
| `run.py` | The one command: starts PX4, the simulator and turret.py, prints PASS/FAIL |
| `simulator.py` | World loop, virtual pilot, scoring, window and viewer |
| `turret_sim.py` | Runs `flight/turret.py` with the virtual camera and pump swapped in |
| `world.py` | Scenarios, drawn people, the pinhole camera |
| `bridge.py` | MAVLink pass-through between PX4 and turret.py, plus the virtual pilot |
| `server.py` | HTTP: camera frames, viewer page, `/fire` |
| `gazebo.py`, `gazebo.sh` | Gazebo mode: writes the world, reads the drone camera, moves the people |
| `controllers.py` | Experimental aiming controllers (`--controller pi`) |
| `compare.sh` | turret.py with two sets of options, every scenario, one table |
| `px4.sh` | Starts PX4 SITL (SIH physics, home = University of Waterloo; `GAZEBO=1` for Gazebo) |
| `setup_mac.sh`, `setup_gazebo.sh` | One-time setup on a Mac. They download into `sim/px4/` and `sim/.venv/` (not committed) |
| `setup_linux.sh` | One-time setup on Ubuntu or Windows WSL2, Gazebo included |
