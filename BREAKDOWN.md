# Kestrel: Project Breakdown

A quick guide to what we're building, how it works, and what your part is.

---

## 1. The idea in one sentence
The drone carries a Raspberry Pi with a camera. The Pi **recognizes a specific person's face** and tells the Pixhawk how to fly so it **follows that person**.

---

## 2. The pieces

| Part | Job |
|---|---|
| **Raspberry Pi 4** | The brain for vision. Runs the camera and face recognition, and decides how to move. |
| **Pi camera (OV5647)** | Looks forward from the drone. |
| **Pixhawk 6C Mini (PX4)** | The flight controller. Keeps the drone stable and does the actual flying. |
| **RC transmitter** | The pilot. Always in charge and can take control back at any moment. |
| **5 V 3 A BEC** | Powers the Pi from the drone battery. |

---

## 3. How it works

```
 camera ──► Pi: find faces ──► Pi: "is this Aaron?" ──► Pi: work out the move ──► Pixhawk flies it
   │            (YuNet)             (SFace)                 (10 times a second)        (Offboard mode)
   └──────────────────────────── repeat about 10–15 times per second ─────────────────────────────┘
```

1. **Detect.** It finds every face in the camera frame.
2. **Recognize.** It compares each face to the people we've "enrolled" and picks the target person. Everyone else is ignored.
3. **Decide the move**, based on where the face is in the picture:

| What the camera sees | What the drone does |
|---|---|
| Face is **left or right** of center | **Turns** (yaws) toward it, up to 45°/s |
| Face looks **small** (person further than 2 m) | Flies **forward**, up to 1.5 m/s (faster the further behind) |
| Face looks **big** (person closer than 2 m) | **Backs off**, up to 0.5 m/s |
| Face is centered and the right size | Holds position |
| **No face** in view | **Hovers** in place |
| Height | Held (or matched to the face, section 5). The pilot can change it with the throttle (section 4) |

4. **Send it.** The Pi sends the Pixhawk a MAVLink speed command ("go forward 0.4 m/s, turn right 10°/s"). PX4 handles the actual flying.

---

## 4. Who's in control (important)

The Pi **never** arms the drone, takes off or takes control. The pilot does all of that.

```
 Take off in POSITION mode (SwC up) ──► flip SwC down (OFFBOARD) ──► drone follows the face
                                              │
                                              └── flip SwC up (or push tilt/turn) ──► pilot has control again
```
The switch has a third position, middle, for turret mode (the water gun). See section 5.

Safety nets already planned in PX4:
- **Pi crashes or the cable comes loose:** after 1 second PX4 switches to **Position mode** and holds still.
- **Pilot pushes the tilt or turn stick:** the Pi asks PX4 for Position mode, and the pilot keeps control until SwC is moved. In the first second after flipping SwC it can take up to a second.
- **Pilot moves the throttle:** tracking carries on and only the height changes. Middle = hold, up = climb, down = descend (not below about 1 m). It does nothing until it has been in the middle once, so a throttle left up from the climb doesn't send the drone up. **Put it back in the middle before flipping SwC up.**
- **The Pi can't read the sticks for 1.5 s:** it stops sending, and PX4 goes to Position mode.
- **No face found:** the Pi tells the drone to hover.
- **No GPS lock:** PX4 won't accept Offboard at all.

---

## 5. Follow mode (SwC down)

Follow mode is `flight/face_follow.py`. The Pi runs it whenever the RC mode switch (SwC) is **down**, and turret mode (`flight/turret.py`) when it's in the **middle**. Nobody has to touch the Pi at the field.

| SwC | PX4 mode | What the Pi runs | Sprays? |
|---|---|---|---|
| **Up** | Position: the pilot flies | keeps running whatever it was running | No |
| **Middle** | Offboard | Turret mode: hover, turn to face people, spray | Yes, if the pump battery is plugged in |
| **Down** | Offboard | **Follow mode**: keep a set distance from a face, spray | Yes, if the pump battery is plugged in |

**How the switch works:** the Pixhawk passes the RC channels to the Pi. A small program on the Pi (`flight/modeswitch.py`) sees where SwC is and starts the matching program. Swapping takes about **5–7 seconds** while the camera restarts. During that time PX4 holds still in Position mode by itself, then the new program takes over. Flipping **up** gives the pilot control instantly, without waiting for anything.

**What follow mode does:**

| Situation | What the drone does |
|---|---|
| Person walks away | Flies forward, up to **1.5 m/s**, slower near them so it can stop in time |
| Person walks closer | Backs off, up to **0.3 m/s** |
| Person at about **2.5 m** | Holds its distance |
| Person moves sideways | Turns to keep them centred, up to 60°/s. It only moves forward or back when they're within 15° of the centre |
| Face missed for a moment | Carries on for 0.3 s |
| Face lost | Hovers, and keeps turning the way they went for 1.5 s |
| Camera freezes | Hovers; the program restarts itself |

- **Spraying:** the same rules as turret mode: face centred, within 3 m and seen for about half a second. At most 10 s without a break and 30 s per run. It stops as soon as the pilot takes over.
- **Which face:** the biggest one in view, so keep other people out of the picture. It can follow only one enrolled person instead (`--target NAME`, after `python3 vision/faces.py enroll NAME`).
- **Height:** it holds the height it had when you flipped SwC, and corrects back to it if it drifts (it used to sink up to 0.4 m in 8 s). **Fly at about 2 m**: higher up, the camera can't see a nearby face.
- **Height from the face (optional, off):** with `--height face` in `flight/follow.service` it stays 0.5 m above the face instead, moving at most 0.3 m/s. By itself it never goes below 1.5 m or above 3 m from the take-off point. No face seen: it holds its height. Turn this on once flight pictures are sharp.
- Anything that looks nearer than 0.5 m is ignored, because those are false "faces".
- These settings are in `flight/follow.service`. Until 2026-12-29 it flew forward at only 0.5 m/s, slower than walking, so the person was out of spray range a third of the time. Now it's up to 1.5 m/s, the most the code allows and about the most worth trying: it only sees faces out to about 4 m.
- **Forward speed (P + I + D, tuned in the simulator on 2026-12-30):** P flies faster the further behind it is, I adds speed while they keep walking away (with P alone it trails a walker by up to 0.7 m), and D brakes as soon as the gap starts closing. In the simulator, with a fifth of the faces missed like in flight, this sprayed about 40% longer than P alone and never lost a brisk walker, which P alone did. For a normal walk it stopped 1.8 m or more away. Someone who stops dead after a brisk walk gets it to about 1.4 m, then it backs off.

**A follow flight:**
1. Full drone battery, half a tank, pump battery plugged in (unplug it to follow without spraying).
2. Take off with SwC **up** and hover at about 2 m, facing the person from about 3 m away.
3. Flip SwC **down**, then wait about 7 seconds.
4. The person walks slowly backwards (it should follow), then a few steps towards it (it should back off).
5. Flip SwC **up** to finish, then land.

**By hand on the Pi** (optional): `~/kestrel/flight/mode.sh status` shows which program is running, and `mode.sh follow` / `mode.sh turret` swaps them.

---

## 6. Your part: PX4 setup in QGroundControl

Everything is in the [`firmware/pixhawk/`](firmware/pixhawk/) folder. Full click-by-click steps are in [`firmware/pixhawk/INSTRUCTIONS.txt`](firmware/pixhawk/INSTRUCTIONS.txt).

**Short version (propellers OFF):**
1. Plug the Pixhawk into the Windows PC by USB and open QGroundControl.
2. **Vehicle Setup → Parameters → Tools → Load from file** → `step1_telem2_and_safety.params`
3. **Tools → Reboot Vehicle**
4. **Load from file** → `step2_telem2_baud.params` (this only works after the reboot)
5. **Reboot Vehicle** again
6. **Vehicle Setup → Flight Modes:** put **Position** and **Offboard** on positions of one RC switch.

**What those files set:**

| Parameter | Value | Meaning |
|---|---|---|
| `MAV_1_CONFIG` | TELEM 2 | Turn on the TELEM2 port for the Pi |
| `MAV_1_MODE` | Onboard | It's a companion computer, not a ground station |
| `SER_TEL2_BAUD` | 921600 | Link speed |
| `COM_OF_LOSS_T` | 1.0 s | How long without Pi commands before the failsafe kicks in |
| `COM_OBL_RC_ACT` | Position mode | What the failsafe switches to |
| `COM_RC_OVERRIDE` | 1 | Sticks override Auto modes; in Offboard the Pi reads them instead, so the throttle doesn't cancel tracking (was 3) |

**Please also check:**
- The Pixhawk gets a **GPS lock** and **Position mode holds steady** in a test hover. Offboard needs a good position estimate.
- Note the **PX4 version** (Vehicle Setup → Summary) and send it to me.

---

## 7. Wiring: Pixhawk TELEM2 → Raspberry Pi

```
 Pixhawk TELEM2 (JST-GH 6-pin)          Raspberry Pi 4 GPIO header
 ─────────────────────────────          ──────────────────────────
 pin 1  5V   ── ✗ DO NOT CONNECT
 pin 2  TX   ───────────────────────►  pin 10  (GPIO15 / RX)
 pin 3  RX   ◄───────────────────────  pin 8   (GPIO14 / TX)
 pin 6  GND  ────────────────────────  pin 6   (GND)
```
- TX goes to RX and RX goes to TX (they cross over).
- The Pi gets its own 5 V 3 A supply. The Pixhawk's TELEM 5 V pin can't power a Pi 4.
- For bench testing, a plain **USB cable from the Pixhawk to the Pi** works too.

---

## 8. Testing plan (in this order, no skipping)

| # | Test | Props | Pass when |
|---|---|---|---|
| 1 | **Dry run:** Pi + camera only, no Pixhawk | n/a | Video shows the face box and the commands make sense |
| 2 | **Bench link:** Pixhawk on USB to the Pi | **OFF** | Pi sees PX4; switching to Offboard is accepted |
| 3 | **Bench TELEM2:** same, but using the TELEM2 wire | **OFF** | Same as #2 |
| 4 | **Failsafe check:** unplug the Pi while in Offboard | **OFF** | PX4 goes to Position within about 1 s |
| 5 | **First flight:** open field, about 2 m up (higher and a level camera can't see faces), `--max-fwd 0.5` | ON | Turns toward the target, holds distance, hovers when they leave |
| 6 | **Tune:** distance, speeds, recognition threshold | ON | Smooth follow |

**For flight tests:** one person flies with a hand on the mode switch. The person being followed knows it's coming. Nobody else within 30 m. In Canada, follow Transport Canada rules: drones over 250 g need registration and a pilot certificate.

---

## 9. Status right now
- ✅ Camera working on the Pi
- ✅ OpenCV face detection, live at about 14 fps
- ✅ Telling faces apart (tested on sample images)
- ✅ Pixhawk and Pi set up and talking over TELEM2
- ✅ Turret mode: hovers, turns to a face and sprays, in flight
- ✅ Follow mode: follows a walking person and sprays them, in flight (December 27, 2026)
- 🛠 Tuning: a higher follow speed, sharper pictures
- ⏸ Person detection: needs 64-bit Pi OS

---

## 10. Glossary
- **PX4:** the flight-control software on the Pixhawk.
- **QGroundControl (QGC):** the PC app for setting up PX4.
- **MAVLink:** the language the Pi and Pixhawk use to talk.
- **Offboard mode:** PX4 mode where an outside computer (our Pi) sends the movement commands.
- **Position mode:** PX4 holds its position using GPS. Our "safe" mode.
- **TELEM2:** a serial port on the Pixhawk; we use it for the Pi.
- **YuNet / SFace:** the two AI models. YuNet *finds* faces; SFace tells *who* it is.
- **Enroll:** teaching the Pi a person's face (about 15 seconds in front of the camera).
