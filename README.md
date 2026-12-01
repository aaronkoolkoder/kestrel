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

## Hardware
- Raspberry Pi 4B running Raspberry Pi OS Bookworm (32-bit)
- Raspberry Pi camera (OV5647 / Camera Module v1)
- Holybro Pixhawk 6C Mini running PX4
- A separate 5 V 3 A BEC to power the Pi on the drone

## Files
| File | What it does |
|---|---|
| `live_faces.py` | Live camera + face boxes and names in the browser → `http://raspberrypi.local:8000` |
| `faces.py` | `enroll NAME` / `recognize` / `list` / `forget`: teach it who is who |
| `face_follow.py` | The follow controller. Sends PX4 velocity setpoints; `--dry-run` to test without a drone |
| `stream.py` | Plain live video in the browser (no OpenCV) |
| `test_opencv.py`, `test_camera.py`, `test_arduino.py` | Hardware checks |
| `camera.py`, `mjpeg.py` | Shared helpers (camera capture, browser video) |
| `BREAKDOWN.md` | Plain-English guide to the project + the PX4 setup for teammates |
| `pixhawk/` | QGroundControl parameter files + instructions for the PX4 setup |
| `usbnet.sh` | One-time boot script: lets a Mac control the Pi over a single USB-C cable, no Wi-Fi |
| `models/` | YuNet (MIT) and SFace (Apache-2.0) ONNX models from [opencv_zoo](https://github.com/opencv/opencv_zoo) |

## Quick start (on the Pi)
```bash
python3 test_opencv.py                 # OpenCV + models OK?
python3 live_faces.py --flip           # watch at http://raspberrypi.local:8000
python3 faces.py enroll Aaron          # look at the camera ~15 s
python3 face_follow.py --dry-run --flip --target Aaron
```

## Wiring: Pixhawk TELEM2 → Pi
| TELEM2 | Pi 4 |
|---|---|
| pin 2 TX | pin 10 (GPIO15 RX) |
| pin 3 RX | pin 8 (GPIO14 TX) |
| pin 6 GND | pin 6 GND |
| pin 1 5V | **not connected** |

PX4 parameters: see [`pixhawk/INSTRUCTIONS.txt`](pixhawk/INSTRUCTIONS.txt).

## Safety
- `face_follow.py` **never arms, takes off or switches modes.** The pilot takes off, then flips the RC switch to **Offboard** to hand over control, and flips back to **Position** to take it back.
- No face in view → hover. Pi stops talking for 1 s → PX4 drops to Position mode. Moving the sticks → the pilot takes over instantly.
- Test in this order: dry run → bench with **props off** → open field, low speed.
- In Canada, follow Transport Canada drone rules (registration and pilot certificate over 250 g; keep 30 m from bystanders under basic operations).

## Tuning
- `--face-size 0.12`: how big the face should be in the frame. Larger means it follows closer.
- `--max-fwd`, `--max-yaw`: speed limits. Start low.
- `MATCH_THRESHOLD` in `faces.py` (0.363): raise it if two people get confused.
