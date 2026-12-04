# Kestrel

**A drone that recognizes a face and follows it.**

The kestrel is the bird that can hang still in the wind, lock onto one target, and track it. Kestrel does the same with a Raspberry Pi 4 and camera: it finds faces, works out *whose* face it is, and steers a PX4 drone to keep that person in frame.

```
 Pi Camera ──► Raspberry Pi 4 ──── MAVLink (TELEM2) ───► Pixhawk 6C Mini (PX4) ──► motors
               • YuNet face detection                     OFFBOARD mode
               • SFace face recognition                   body-frame velocity + yaw rate
               • follow controller
```

## Status
| | |
|---|---|
| Camera (OV5647) on the Pi | ✅ working |
| OpenCV 4.6 on the Pi | ✅ working |
| Live face detection in the browser | ✅ ~14 fps on a Pi 4 |
| Recognizing distinct faces | ✅ tested on sample images; live enrollment next |
| Pixhawk link + face follow | 🛠 code written, bench test next |
| Turret mode (hover, turn to nearest person) | 🛠 code written; needs 64-bit Pi OS for person detection, then bench test |
| Follow mode (`turret.py --follow`: fly after the person) | 🛠 passes in the simulator; bench test next |
| Laptop simulator (`turret.py --sim`) | ✅ PX4 SITL + 3D Gazebo world (Mac tested; Windows via WSL2 untested), see [`sim/README.md`](sim/README.md) |

## Hardware
- Raspberry Pi 4B running Raspberry Pi OS Bookworm (32-bit)
- Raspberry Pi camera (OV5647 / Camera Module v1)
- Holybro Pixhawk 6C Mini running PX4
- A separate 5 V 3 A BEC to power the Pi on the drone

## Layout
```
vision/     camera + OpenCV: detecting and recognizing faces/people, browser video
flight/     talking to the Pixhawk and the pump: face follow + turret mode
firmware/   code/config that runs on other boards: Arduino sketch, PX4 parameter files
tests/      hardware checks and unit tests
scripts/    one-time Pi setup (packages, USB-C networking)
sim/        laptop simulator: runs flight/turret.py against simulated PX4 + a virtual camera
```
Run everything from the repo root (`~/kestrel` on the Pi), e.g. `python3 flight/turret.py`.

| File | What it does |
|---|---|
| **vision/** | |
| `vision/live_faces.py` | Live camera + face boxes and names in the browser → `http://raspberrypi.local:8000` |
| `vision/faces.py` | `enroll NAME` / `recognize` / `list` / `forget`: teach it who is who |
| `vision/detectors.py` | Person (YOLO11n) and face (YuNet) detectors for `turret.py` |
| `vision/aim.py` | Turret aiming math + fire rule |
| `vision/camera.py`, `vision/mjpeg.py` | Shared helpers (camera capture, browser video) |
| `vision/stream.py` | Plain live video in the browser (no OpenCV) |
| `vision/models/` | YuNet (MIT) and SFace (Apache-2.0) ONNX models from [opencv_zoo](https://github.com/opencv/opencv_zoo) |
| **flight/** | |
| `flight/face_follow.py` | The follow controller. Sends PX4 velocity setpoints; `--dry-run` to test without a drone |
| `flight/turret.py` | **Turret mode** (water gun): hover in place, turn to face a person, squirt when centred. `--dry-run`, `--fire`, `--fake-pump` |
| `flight/vehicle.py` | Pixhawk MAVLink link shared by `face_follow.py` and `turret.py` |
| `flight/pump.py` | Water pump on GPIO18 through a MOSFET. Run it alone for a bench/LED test |
| `flight/turret.service` | systemd unit that starts turret mode at boot |
| **firmware/** | |
| `firmware/pixhawk/` | QGroundControl parameter files + instructions for the PX4 setup |
| `firmware/arduino/serial_test/` | Arduino serial test sketch |
| **tests/** | |
| `tests/test_opencv.py`, `tests/test_camera.py`, `tests/test_arduino.py` | Hardware checks |
| `tests/test_aim.py` | Unit tests for `aim.py` (`python3 tests/test_aim.py -v`, runs anywhere) |
| **scripts/** | |
| `scripts/setup.sh` | Installs the Pi packages (needs internet) |
| `scripts/usbnet.sh` | One-time boot script: lets a Mac control the Pi over a single USB-C cable, no Wi-Fi |
| **sim/** | |
| `sim/run.py` | The simulator in one command (`python3 flight/turret.py --sim walk` runs it). See [`sim/README.md`](sim/README.md) |
| `BREAKDOWN.md` | Plain-English guide to the project + the PX4 setup for teammates |

## Quick start (on the Pi)
```bash
python3 tests/test_opencv.py           # OpenCV + models OK?
python3 vision/live_faces.py --flip    # watch at http://raspberrypi.local:8000
python3 vision/faces.py enroll Aaron   # look at the camera ~15 s
python3 flight/face_follow.py --dry-run --flip --target Aaron
```

## Turret mode (water gun)
The drone holds its spot (Position hold from GPS, so **outdoors only**) and only turns (yaw) to keep the nearest person (biggest box) on the crosshair. It stays locked on that person and only switches when someone else's box is clearly bigger (`--switch-ratio`, default 1.3x), so two people at about the same distance don't make it twitch back and forth. It uses the person's momentum: it turns at the rate they're walking around the drone and aims 0.2 s ahead of them, the camera-to-motor delay on a Pi (`--yaw-ff`, `--lead`). When the predicted position stays within ±5% of the crosshair for 5 frames in a row, it fires a 0.3 s burst. After that it waits 1.5 s and stops after 20 bursts.

Person detection needs **64-bit Pi OS** (Ultralytics/PyTorch don't run on 32-bit). On 32-bit, use `--detect face`.
```bash
pip install ultralytics "numpy<2" pymavlink gpiozero --break-system-packages
(cd vision && yolo export model=yolo11n.pt format=ncnn imgsz=320)  # ~15 fps on a Pi 4 at 320 px

python3 flight/turret.py --dry-run --flip                     # 1. no drone, no pump: watch :8000
python3 flight/pump.py                                        # 2. pump/LED alone: 3 short bursts
python3 flight/turret.py --dry-run --flip --fire              # 3. bench: real pump fires at you, no drone
python3 flight/turret.py --device /dev/ttyAMA0 --flip         # 4. TELEM2, PROPS OFF: check status + yaw sign
python3 flight/turret.py --device /dev/ttyAMA0 --flip --fire  # 5. flight, after 1-4 work
```
**Start automatically at boot** (no laptop at the field): `flight/turret.service` runs `flight/turret.py` (no `--fire`) whenever the Pi powers on, and retries every 5 s until the Pixhawk answers.
```bash
sudo cp ~/kestrel/flight/turret.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now turret
journalctl -u turret -f          # watch it
sudo systemctl stop turret       # stop it before running camera/Pixhawk scripts by hand
```

- With a Pixhawk connected, the pump fires only when the drone is **armed and in Offboard**. Without `--fire` it never fires.
- In Offboard it holds the position it had when you flipped the switch. Flip back to Position to take over.
- Spray hits off to one side? Shift the crosshair with `--aim-x 0.03` (positive = right).
- Firing at people too far away to reach? Use `--min-height 0.3`: it then fires only when the person's box fills at least 30% of the image height.
- Camera Module 3 Wide: add `--height 360` to keep the full 120° view.
- Video file instead of the camera: `--source video.mp4`.

**Follow mode** (`--follow`): the drone mostly just turns. It only flies when the person is about to leave a comfort band of 4–6 m (`--follow-dist 5`, `--follow-band 1`), then stops again once they're back at about 5 m. Speed changes are ramped (`--accel 1` m/s²) and it brakes early, so it never lurches: every lurch tilts the drone, which shakes the camera and the aim. It guesses distance from the person's box height, holds the height it had when you switched to Offboard, flies at most 1.5 m/s (`--max-speed`), and never goes more than 15 m from where Offboard started (`--leash`). If someone walks at it, it backs away (up to 1.2 m/s, `--max-back`); backing up is blind, so keep the space behind it clear. Someone sitting or crouching looks further away than they are, so keep `--follow-dist` generous. Test it in the simulator first, then outdoors with plenty of room.

**Mount the camera tilted about 15° down** (`--tilt 15`, the default) and hover around 2.5 m for follow mode. Up close, people's feet then stay in view down to about 3.6 m. With only 5° of tilt, feet leave the image far sooner and the distance guess goes wrong. Set `--tilt` to however your camera is actually mounted.
```bash
python3 flight/turret.py --device /dev/ttyAMA0 --flip --follow         # after steps 1-5 above work
```

## Simulator (laptop, no drone)
Runs this `turret.py`, unchanged, against simulated PX4 firmware and a virtual camera full of walking people, then prints PASS/FAIL. It always uses the code as it is in your checkout, uncommitted edits included.
```bash
sim/setup_mac.sh && sim/setup_gazebo.sh           # once on a Mac; Ubuntu / Windows (WSL2): sim/setup_linux.sh
python3 flight/turret.py --sim walk               # turret mode, in a 3D Gazebo world
python3 flight/turret.py --sim lead --follow      # follow mode; any turret.py option works with --sim
```
It runs `turret.py` at Raspberry Pi 4 speed. Scenarios, scoring, Windows setup: [`sim/README.md`](sim/README.md).

**Pump wiring** (logic-level MOSFET such as IRLB8721; legs Gate, Drain, Source with the text facing you):

| From | To |
|---|---|
| Pi pin 12 (GPIO18) | 180 Ω → Gate |
| Gate | 15 kΩ → GND |
| Source | pump battery − **and** Pi GND (pin 20) |
| Drain | pump − |
| pump battery + | pump + (never to the Pi) |
| Schottky diode | across the pump, stripe toward + |

IRF520 parts and modules won't switch from 3.3 V. Don't use them.

## Wiring: Pixhawk TELEM2 → Pi
| TELEM2 | Pi 4 |
|---|---|
| pin 2 TX | pin 10 (GPIO15 RX) |
| pin 3 RX | pin 8 (GPIO14 TX) |
| pin 6 GND | pin 6 GND |
| pin 1 5V | **not connected** |

PX4 parameters: see [`firmware/pixhawk/INSTRUCTIONS.txt`](firmware/pixhawk/INSTRUCTIONS.txt).

## Safety
- `face_follow.py` **never arms, takes off or switches modes.** The pilot takes off, then flips the RC switch to **Offboard** to hand over control, and flips back to **Position** to take it back.
- No face in view → hover. Pi stops talking for 1 s → PX4 drops to Position mode. Moving the sticks → the pilot takes over instantly.
- Turret mode: only spray people who agreed to it. Under Transport Canada basic rules, anyone within 30 m who isn't part of your crew counts as a bystander, so check how that applies before flying near the people you're targeting.
- Test in this order: dry run → bench with **props off** → open field, low speed.
- In Canada, follow Transport Canada drone rules (registration and pilot certificate over 250 g; keep 30 m from bystanders under basic operations).

## Tuning
- `--face-size 0.12`: how big the face should be in the frame. Larger means it follows closer.
- `--max-fwd`, `--max-yaw`: speed limits. Start low.
- `MATCH_THRESHOLD` in `vision/faces.py` (0.363): raise it if two people get confused.
