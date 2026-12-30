# Kestrel

**A drone that recognizes a face and follows it.**

The kestrel is the bird that can hang still in the wind, lock onto a target, and track it. Kestrel does the same with a Raspberry Pi 4 and camera: it finds faces, works out *whose* face it is, and steers a PX4 drone to keep that person in frame.

| Hovering | Shooting water at a person | Turning to face a person |
|:---:|:---:|:---:|
| <img src="docs/media/hover.gif" width="260" alt="Kestrel hovering"> | <img src="docs/media/follow.gif" width="260" alt="Kestrel flying near a person walking across a field"> | <img src="docs/media/sprayed.gif" width="260" alt="A person wiping their head after being sprayed, with Kestrel behind them"> |

```
 Pi Camera ──► Raspberry Pi 4 ──── MAVLink (TELEM2) ───► Pixhawk 6C Mini (PX4) ──► motors
               • YuNet face detection                     OFFBOARD mode
               • SFace face recognition                   body-frame velocity + yaw rate
               • follow controller
```

## Status
| | |
|---|---|
| Camera (wide-angle OV5647, 90° across) on the Pi | ✅ working, lens calibrated |
| OpenCV 4.6 on the Pi | ✅ working |
| Live face detection in the browser | ✅ ~14 fps on a Pi 4 |
| Recognizing distinct faces | ✅ tested on sample images; live enrollment next |
| Pixhawk link over TELEM2 (921600 baud) | ✅ working in flight |
| Flying with the Pi on board | ✅ test flights December 2026, logs in [`logs/flight/`](logs/flight/) |
| Turret mode: turn to face a person | ✅ tracked faces in flight (up to ~97 s, 240° of turning) |
| Water gun | ✅ sprayed in flight in both modes (December 27, 2026) |
| Face follow (SwC down) | ✅ followed and sprayed a walking person in flight, up to ~90 s at a time |
| Carrying a full tank (150 ml) | ⚠️ only on a fully charged battery, short gentle flights (see [Flying](#flying)) |
| Person detection (YOLO) | ⏸ needs 64-bit Pi OS; the drone uses face detection |

## Hardware
- F450 frame, 2212 920 kV motors, 1045 props, 30 A ESCs
- 3S 2500 mAh 60C LiPo (XT60)
- Holybro Pixhawk 6C Mini running PX4 v1.16, GPS with compass on a mast
- Raspberry Pi 4B running Raspberry Pi OS Bookworm (32-bit), powered by a separate 5 V 3 A UBEC, with a 30 mm fan
- Wide-angle Raspberry Pi camera (OV5647, sold as 120°, measured 90° across)
- Water gun: geared piston pump on GPIO18 through a MOSFET, its own 14500 500 mAh cell, ~150 ml tank
- About 1.36 kg with the drone battery and an empty tank

<img src="docs/media/drone.webp" width="620" alt="Kestrel on the grass: F450 frame, GPS mast, Pixhawk on top, Raspberry Pi and camera underneath">

| Pi, camera and water gun | Soldering the ESCs |
|:---:|:---:|
| <img src="docs/media/pi-and-pump.webp" height="300" alt="The Raspberry Pi and water gun nozzle under the frame"> | <img src="docs/media/soldering.webp" height="300" alt="Soldering the speed controllers to the F450 power board"> |

## Layout
```
vision/     camera + OpenCV: detecting and recognizing faces/people, browser video
flight/     talking to the Pixhawk and the pump: face follow + turret mode
firmware/   code/config that runs on other boards: Arduino sketch, PX4 parameter files
tests/      hardware checks and unit tests
scripts/    one-time Pi setup (packages, USB-C networking)
sim/        closed-loop PX4 SITL simulation of turret.py / face_follow.py
sim/simulator/  our own simulator: fly the drone in a browser, replay the real flights
docs/       wiring diagram, pictures and GIFs
```
Run everything from the repo root (`~/kestrel` on the Pi), e.g. `python3 flight/turret.py`.

| File | What it does |
|---|---|
| **vision/** | |
| `vision/live_faces.py` | Live camera + face boxes and names in the browser → `http://raspberrypi.local:8000` |
| `vision/faces.py` | `enroll NAME` / `recognize` / `list` / `forget`: teach it who is who |
| `vision/detectors.py` | Person (YOLO11n) and face (YuNet) detectors for `turret.py` |
| `vision/aim.py` | Turret aiming math + fire rule |
| `vision/calibrate_lens.py` | Measures the camera's field of view with a checkerboard shown on a monitor |
| `vision/camera.py`, `vision/mjpeg.py` | Shared helpers (camera capture, browser video) |
| `vision/snapshots.py` | Saves pictures in flight, to see afterwards why it lost someone |
| `vision/stream.py` | Plain live video in the browser (no OpenCV) |
| `vision/models/` | YuNet (MIT) and SFace (Apache-2.0) ONNX models from [opencv_zoo](https://github.com/opencv/opencv_zoo) |
| **flight/** | |
| `flight/face_follow.py` | The follow controller, which also sprays with `--fire`. Sends PX4 velocity setpoints; `--dry-run` to test without a drone |
| `flight/turret.py` | **Turret mode** (water gun): hover in place, turn to face a person, squirt when centred. `--dry-run`, `--fire`, `--fake-pump` |
| `flight/vehicle.py` | Pixhawk MAVLink link shared by `face_follow.py` and `turret.py` |
| `flight/pump.py` | Water pump on GPIO18 through a MOSFET. Run it alone for a bench/LED test |
| `flight/turret.service` | systemd unit that starts turret mode at boot |
| `flight/turret-face-mode.conf` | Our drone's own settings on top of it: face mode, aim correction, 3 m firing limit, firing on |
| `flight/follow.service` | systemd unit for follow mode (slow test settings), started by the mode switch |
| `flight/modeswitch.py`, `flight/modeswitch.service` | Runs turret or follow mode to match the RC mode switch (SwC) |
| `flight/mode.sh` | Swap turret/follow by hand, or show which is running |
| **firmware/** | |
| `firmware/pixhawk/` | QGroundControl parameter files + instructions for the PX4 setup |
| `firmware/arduino/serial_test/` | Arduino serial test sketch |
| **tests/** | |
| `tests/test_opencv.py`, `tests/test_camera.py`, `tests/test_arduino.py` | Hardware checks |
| `tests/test_face_finder.py`, `tests/test_vehicle.py`, `tests/test_pump.py`, `tests/test_snapshots.py`, `tests/test_calibrate_lens.py` | Unit tests, run the same way |
| `tests/test_aim.py` | Unit tests for `aim.py` (`python3 tests/test_aim.py -v`, runs anywhere) |
| **scripts/** | |
| `scripts/setup.sh` | Installs the Pi packages (needs internet) |
| `scripts/usbnet.sh` | One-time boot script: lets a Mac control the Pi over a single USB-C cable, no Wi-Fi |
| `logs/flight/` | PX4 flight logs (`.ulg`) with a table of what happened in each; GPS positions are blanked |
| `docs/pi-wiring.webp` | Wiring diagram for the Pi header (see [Wiring](#wiring-pi-header)) |
| `BREAKDOWN.md` | Plain-English guide to the project + the PX4 setup for teammates |

## Quick start (on the Pi)
```bash
python3 tests/test_opencv.py           # OpenCV + models OK?
python3 vision/live_faces.py           # watch at http://raspberrypi.local:8000 (won't load? see below)
python3 vision/faces.py enroll Aaron   # look at the camera ~15 s
python3 flight/face_follow.py --dry-run --target Aaron
```

Camera page won't load over a direct Ethernet cable? The Pi may only have an IPv6 address there, and the page is IPv4. Run `ssh -N -L 8000:127.0.0.1:8000 drone@raspberrypi.local` on the PC and open http://localhost:8000 instead.

## Turret mode (water gun)
The drone holds its spot (Position hold from GPS, so **outdoors only**) and only turns (yaw) to keep the nearest person (biggest box) on the crosshair. It stays locked on that person and only switches when someone else's box is clearly bigger (`--switch-ratio`, default 1.3x), so two people at about the same distance don't make it twitch back and forth. When the person stays within ±5% of the crosshair for about half a second (8 frames at 15 fps), it sprays without a break until they leave it (0.3 s of grace for a missed frame). It rests 1.5 s after 10 s of spraying, and stops after `--max-spray` (30 s, about one tank).

Person detection needs **64-bit Pi OS** (Ultralytics/PyTorch don't run on 32-bit). On 32-bit, use `--detect face`.
The camera is mounted the right way up, so the commands below have no `--flip`. Add `--flip` only if the picture at :8000 is upside down.
```bash
pip install ultralytics "numpy<2" pymavlink gpiozero --break-system-packages
(cd vision && yolo export model=yolo11n.pt format=ncnn imgsz=320)  # ~15 fps on a Pi 4 at 320 px

python3 flight/turret.py --dry-run                            # 1. no drone, no pump: watch :8000
python3 flight/pump.py                                        # 2. pump/LED alone: 3 short bursts
python3 flight/turret.py --dry-run --fire                     # 3. bench: real pump fires at you, no drone
python3 flight/turret.py --device /dev/ttyAMA0                # 4. TELEM2, PROPS OFF: check status + yaw sign
python3 flight/turret.py --device /dev/ttyAMA0 --fire         # 5. flight, after 1-4 work
```
**Start automatically at boot** (no laptop at the field): `flight/turret.service` runs `flight/turret.py` whenever the Pi powers on, and retries every 5 s until the Pixhawk answers. On its own it has no `--fire`; our drone's `flight/turret-face-mode.conf` adds `--fire`, so **unplug the pump battery to fly without spraying**.
```bash
sudo cp ~/kestrel/flight/turret.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now turret
journalctl -u turret -f          # watch it
sudo systemctl stop turret       # stop it before running camera/Pixhawk scripts by hand
```
**Follow mode, picked with SwC:** `flight/follow.service` runs `face_follow.py` with these settings: keeps 2.5 m away, up to 1.5 m/s forward and 0.3 m/s back, turns up to 60°/s. It sprays by the same rules as turret mode (`--fire`; `--aim-x` and `--aim-y` must match `flight/turret-face-mode.conf`). `flight/modeswitch.service` watches the RC mode switch (channel 5, which `vehicle.py` reads from the Pixhawk) and runs the matching program:

| SwC | PX4 mode | Pi runs |
|---|---|---|
| up | Position (pilot flies) | whatever was running (turret after boot) |
| middle | Offboard | `turret.py` |
| down | Offboard | `face_follow.py` |

A swap restarts the camera (about 5-20 s); meanwhile PX4 holds in Position mode by itself and goes back into Offboard once the new program sends setpoints. Needs step 5 of the PX4 setup (middle and down both Offboard).
```bash
sudo cp ~/kestrel/flight/follow.service ~/kestrel/flight/modeswitch.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now modeswitch     # once
~/kestrel/flight/mode.sh status    # which program is running (mode.sh follow|turret swaps by hand)
```
If the Pi camera stops giving frames (on the drone it stalled every few minutes until the camera cable was reseated), `turret.py` prints `CAMERA STALLED`, switches the pump off, sends a hold and exits; the service restarts it with a fresh camera about 5 s later. While it waits for the camera, `vehicle.py` keeps sending "hold here, don't turn" so the drone doesn't carry on turning. Once the script exits, PX4 drops out of Offboard about 1-2 s later. When the restarted script starts sending again, PX4 goes back into Offboard by itself (the switch is still on Offboard), and the turret carries on from where the drone is. Flip to Position if you'd rather it didn't. `scripts/setup.sh` also stops the desktop's audio/video service (WirePlumber) probing the camera at login, so it can't grab the camera before `turret.py` does. By hand:
```bash
sudo mkdir -p /etc/wireplumber/main.lua.d && sudo cp ~/kestrel/scripts/wireplumber/51-kestrel-no-cameras.lua /etc/wireplumber/main.lua.d/
```

- In both modes, with a Pixhawk connected, the pump fires only when the drone is **armed and in Offboard**. Without `--fire` it never fires.
- In Offboard it holds the position it had when you flipped the switch. Flip back to Position to take over.
- Spray hits off to one side? Shift the crosshair with `--aim-x 0.03` (positive = right).
- **Aiming:** it turns toward the person by compass heading (`aim.HeadingTracker`). It remembers which way the drone pointed when each frame was taken, so camera delay doesn't make it overshoot, and it turns at the person's own speed round the drone, so it keeps a walking person centred and can fire at them. Lost them? It keeps turning their way for `--search 1.5` s, then holds. `--yaw-gain 1.5` = deg/s of turn per degree off target; `--max-yaw 45` caps it (PX4 itself allows up to `MC_YAWRATE_MAX`, 200 deg/s, in Offboard).
- **Range (face mode):** YuNet needs a face about 10 px wide in the image it's given. The whole 640x480 frame is shrunk to 320x240 to keep it at ~48 ms on the Pi, which with our wide lens (90° across) only finds faces out to about 2.5 m. So it also looks at 320x240 pieces of the full-resolution frame (same cost, twice the detail):
  - **Nobody tracked yet:** every other frame searches one section of the frame, mostly those level with the camera. New people are spotted reliably out to about 4 m, and about a quarter of the time at 5 m (YuNet on the Pi, with a shrunk portrait pasted into pictures from its camera).
  - **Tracking someone:** it looks at a window around that face, which keeps them to about 5 m. The whole frame is still checked every 5th frame, so while it tracks one person it notices others within about 2.5 m.
  - `--no-window` turns both off. A normal 53.5° lens doubles all these distances.
- **False faces:** `--min-range 0.5` (default) ignores anything that looks nearer than 0.5 m. On the bench YuNet took a laptop and cables for a face filling the picture, and the biggest face wins. Small ones (a spotted object, shoes) score low and flicker, so a new face is only acted on once it has scored 0.8 and stayed for 3 frames in a row (0.2 s). Still watch the video page before using `--fire`.
- **Losing and finding a face:** a lost face is still looked for where it was for `--hold 0.7` s. For `--relock 2` s after that, a face near the same spot is taken back at once, without the 0.8 score and 3 frames a new face needs. `--ev 1` brightens the picture for faces against a bright sky (not yet tested in sun).
- **Why did it lose me?** `--snapshots FOLDER` saves a picture a second, and one whenever it loses the face, while it's in control. Works in turret and follow mode. Our drone keeps them on the Pi in `~/snapshots/run_NNN` (follow mode: `run_NNN_follow`), about 17 KB each; the oldest runs are deleted beyond 3000 pictures.
- **Frame rate:** `--rate` sets the maximum frames per second (default 10). On a Pi 4 with 32-bit Pi OS in face mode the loop manages about 15 fps while someone watches the video page and about 18 when nobody does (face detection takes ~48 ms a frame; the page's JPEG takes ~13 ms and is only made while the page is open). The pump still waits ~0.5 s on target at any rate (`--lock-frames` overrides). Up to 2 frames in a row without a face don't start that count again, because in flight the face drops out for a frame now and then; a face that's off-centre or too far away does.
- **Field of view:** angles and distances depend on `--hfov` (default 90, measured on the drone's lens; it's sold as "120°"). Changed the camera or lens? Run `vision/calibrate_lens.py` (steps at the top of the file). Too small a number makes distances read too far, so `face_follow.py` would fly **much too close** (0.2 m in the simulator with 53.5).
- **Firing range (face mode):** `--max-range 5` (default) fires only at faces it estimates at most 5 m away, worked out from the face's width (the video shows the distance, and "too far" beyond it). It still turns toward people further out. Set it to how far the spray really reaches once you've measured it; `0` = no limit. Our drone uses 3 (see [Spray test](#spray-test)).
- Person mode: firing at people too far away to reach? Use `--min-height 0.3`: it then fires only when the person's box fills at least 30% of the image height.
- Camera Module 3 Wide: add `--height 360` to keep the full 120° view.
- Laptop/simulator test: `--source video.mp4` instead of the camera, and `--device udpin:0.0.0.0:14540` for PX4 SITL.
- **Simulator:** open `sim/simulator/index.html` in a browser (nothing to install). It's this drone's measured weight, lift, motors, battery and water jet, flown by a copy of PX4's control code with our settings, plus the turret and follow logic. *Fly* tests a flight first (water, wind, weak battery, weak motor, a walking person). *Real flights* plays 27 logged flights next to a simulated drone that gets the same stick inputs. With PX4 holding height, motor power matches the real flights within about 1% and height mostly within 0.5 m. Hand-flown flights drift apart, because nobody corrects the simulated drone. The drone is modelled from photos and standard part sizes; leg height, camera and nozzle positions are good to about 1 cm. It needs a browser with graphics acceleration on to run cool; without it, it still works, but slower.
  - `node sim/simulator/check.js` compares every flight, `node sim/simulator/battery_test.js` tests the battery warning, `python sim/simulator/extract_flights.py <log or folder>` adds new logs (without GPS locations), `python sim/simulator/build.py` packs everything into one file for a phone.

  | Turret mode, spraying | What the Pi sees |
  |:---:|:---:|
  | <img src="docs/media/sim-turret.gif" width="380" alt="The simulated drone spraying a simulated person"> | <img src="docs/media/sim-pi-view.gif" width="380" alt="The simulated camera view with a box around the face"> |

  A real flight replayed next to the simulated drone:

  <img src="docs/media/sim-replay.gif" width="480" alt="Real and simulated drone side by side with height, battery and motor readings">

- **Stick test:** `sim/stick_test.py` flies both scripts in PX4 SITL with a simulated transmitter: throttle changes the height, tilt takes over; the pump runs only in Offboard; and that follow mode keeps its height (`hold`, `face`). `--miss 0.35` hides the face in a third of the frames, like in flight.
- **Closed-loop simulation:** `sim/run_sim.py` flies the real `turret.py` / `face_follow.py` in PX4 SITL (Gazebo x500) with a virtual camera and face detector timed like the Pi (simulated people walk, jog, run; camera stalls). `python3 sim/analyze.py` writes plots and a summary to `sim/out/`. See the top of `sim/run_sim.py` for how to start PX4.

### Spray test
Measured on the ground on 2026-12-15 (gun level, camera about 11° down, 0.3-10 s sprays). Positions are read from the drone's camera, so they are good to a few cm.

| Distance | Left/right | Height |
|---|---|---|
| ~1.8 m | 4 cm left, on the crosshair after `--aim-x -0.022` | `--aim-y -0.26` puts the crosshair here |
| ~2.4-2.5 m | within ~1 cm of the corrected crosshair | ~10 cm below the crosshair |

- Best range is 2-2.5 m. Beyond that is not tested; expect roughly 20 cm of drop at 3 m.
- The drone only turns left and right. The gun is level, so fly at the height you want to hit.
- These settings are in `flight/turret-face-mode.conf`. Moved the camera or the gun? Test again: props off, drone level on a table, paper on a wall 2 m away at gun height, `python3 flight/pump.py --burst 0.3 --count 1`, then set `--aim-x` to (wet spot's x - 320) / 320 in the 640-wide picture.

**Pump wiring** (see the [wiring diagram](#wiring-pi-header) below; logic-level MOSFET such as IRLB8721 or IRLZ44N; legs Gate, Drain, Source with the text facing you):

| From | To |
|---|---|
| Pi pin 12 (GPIO18) | 180 Ω → Gate |
| Gate | 15 kΩ → GND |
| Source | pump battery − **and** Pi GND (pin 20) |
| Drain | pump − |
| pump battery + | pump + (never to the Pi) |
| Schottky diode | across the pump, stripe toward + |

IRF520 parts and modules won't switch from 3.3 V. Don't use them. An IRLZ44N works but is only partly on at 3.3 V, so it runs warmer: fine for a small pump in short bursts; if it gets too hot to touch, use an IRLB8721 or add a heatsink. The SD103B diode suits a small pump; for a bigger one use a 1N5819 or SS34.

## Wiring (Pi header)
![Raspberry Pi wiring: UBEC, fan, Pixhawk TELEM2 and the water pump](docs/pi-wiring.webp)

| Pi pins | Goes to |
|---|---|
| 2 (5 V), 14 (GND) | UBEC 5 V out from the drone battery: powers the Pi |
| 4 (5 V), 9 (GND) | 30 mm fan |
| 6 (GND), 8 (TX), 10 (RX) | Pixhawk TELEM2 (below) |
| 12 (GPIO18), 20 (GND) | pump MOSFET (above) |

Pin 1 is the corner pin at the SD-card end; even pins are the row along the board edge.
- Powering through pin 2 skips the Pi's own fuse: use a good 5-5.2 V UBEC rated 3 A or more, and **never plug in USB-C power at the same time**.
- Run the pump current on thick wires straight from the MOSFET source to the pump battery −; the wire to Pi pin 20 only joins the grounds and can be thin.

### Pixhawk TELEM2 → Pi
| TELEM2 | Pi 4 |
|---|---|
| pin 2 TX | pin 10 (GPIO15 RX) |
| pin 3 RX | pin 8 (GPIO14 TX) |
| pin 6 GND | pin 6 GND |
| pin 1 5V | **not connected** |

PX4 parameters: see [`firmware/pixhawk/INSTRUCTIONS.txt`](firmware/pixhawk/INSTRUCTIONS.txt). Step 5 there (`step3_battery_motors_limits.params`) holds the flight settings from the December 2026 test flights: correct battery voltages, an automatic landing at 30% battery, the motors' full 2000 µs range, and gentle climb, tilt and speed limits for carrying the tank on 3S.

## Flying
**Mode switch (SwC, RC channel 5):**

| SwC | PX4 | Pi | Sprays? |
|---|---|---|---|
| **up** | Position: the pilot flies | keeps running what it was | no |
| middle | Offboard | turret mode: turn to the face, spray | yes, if the pump battery is plugged in |
| down | Offboard | follow mode: keep 2.5 m from the face, spray | yes, if the pump battery is plugged in |

Arm and take off with SwC **up**; flip **up** to take back control at any time. Swapping between middle and down takes about 5-7 s, while PX4 holds still in Position mode. Channel 6 is the kill switch.

**Flown so far (December 27, 2026, 0 °C, water on board):**
- Follow mode followed a walking person for 91 s over 29 m and sprayed them 9 times (13 s in all). It saw the face about 75-85% of the time.
- What limits it: walking was faster than its 0.5 m/s, so the person was beyond the 3 m spray range for a third of the time (since 2026-12-30 up to 1.5 m/s with P + I + D speed control, not flown yet), and it loses a face that turns away.
- It used 15-20% of the battery per minute.

**Power (from the December 2026 flight logs):**
- About 2.8 kg of lift at full throttle on a full battery (2.5 kg at 60%), counting how far the battery voltage drops at that load. That's 2.0× the weight with an empty tank and 1.8× with a full one (1.6× at 60% battery); 2× is the usual minimum for comfortable flying. The old 1900 cap cost about 11%. Worked out with `sim/simulator`, whose motors and battery are fitted to these logs.
- Hovering takes about 56% of the motor range with an empty tank on a full battery and 61% with a full one (62% and 68% at 60% battery): **water only on a fully charged pack, about 2 minutes, gentle, calm days.**
- The packs sag 0.2-0.4 V per cell at hover (about 45 mΩ in total), so keep them warm in cold weather.
- PX4 lands by itself at 30% battery and limits climb (1 m/s), tilt (25°) and speed (3 m/s): see step 5 of the PX4 setup.

**Before each flight:** camera lens clean (a smudge hazes the picture and cuts the face range), battery strapped down (it fell out of contact in flight once), props firm (finger-tight nut plus an eighth of a turn with a wrench), kill switch off, SwC up, 10+ satellites.

## Safety
- `face_follow.py` and `turret.py` **never arm, take off or take control.** The pilot takes off in Position (SwC up), then flips SwC to middle or down to hand over control, and flips back **up** to take it back.
- No face in view → hover. Pi stops talking for 1 s → PX4 drops to Position mode. Tilt or turn stick → the pilot takes over. The throttle only changes the height, once it has been in the middle (needs `COM_RC_OVERRIDE` = 1; see BREAKDOWN.md section 4).
- Turret and follow mode: only spray people who agreed to it. Under Transport Canada basic rules, anyone within 30 m who isn't part of your crew counts as a bystander, so check how that applies before flying near the people you're targeting.
- Test in this order: dry run → bench with **props off** → open field, low speed.
- In Canada, follow Transport Canada drone rules (registration and pilot certificate over 250 g; keep 30 m from bystanders under basic operations).

## Tuning
- `--distance 2.0`: metres to keep from the face (worked out from the face's size in the image). Under 1 m is refused. `flight/follow.service` uses 2.5.
- `--max-fwd 1.5`, `--max-back 0.5`, `--max-yaw 45`: speed limits. `flight/follow.service` uses 1.5 forward, 0.3 back and 60 deg/s.
- `--fwd-gain 1.0`, `--fwd-i 0`, `--fwd-d 0`: forward speed from the distance (P + I + D): m/s per metre it's behind, m/s more per second it stays behind (catches up with a walker), and m/s per m/s the gap opens or closes (brakes when they stop). `flight/follow.service` uses 2, 0.5 and 1, the best in the simulator (2026-12-30). Near the person it never flies faster than it can stop: 1.0 m/s at `--distance`, the full 1.5 m/s from 0.35 m further.
- `--yaw-gain 1.5`: deg/s of turn per degree the face is off.
- **Fly at about 2 m.** With the camera level, a standing person's face is only in frame from 1.2 m away at 2.5 m up, 1.9 m at 3 m up and 3.3 m at 4 m up, and a new face is hard to detect beyond about 4 m.
- `MATCH_THRESHOLD` in `vision/faces.py` (0.363): raise it if two people get confused.
