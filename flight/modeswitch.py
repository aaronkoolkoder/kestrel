#!/usr/bin/env python3
"""Pick turret or follow mode from the RC mode switch (SwC, channel 5).

  SwC up      (low PWM)  -> PX4 Position: the pilot flies; whichever program is running stays
  SwC middle             -> PX4 Offboard + turret.py      (turn to face people, spray)
  SwC down    (high PWM) -> PX4 Offboard + face_follow.py (follow a face)

The running program (both use vehicle.py) writes the switch's PWM to /dev/shm/kestrel_swc
several times a second; this watcher swaps turret.service and follow.service to match.
A swap restarts the camera (~5-20 s). While nothing is sending setpoints, PX4 leaves
Offboard and holds in Position mode by itself, then goes back into Offboard when the
new program starts sending (the switch is still in Offboard). Flip SwC up at any time
to take control back.

Runs as root from flight/modeswitch.service (enabled at boot). Turret mode is what starts
at boot; with no RC signal, or the switch up, nothing is swapped.
"""
import os
import subprocess
import time

SWC_FILE = "/dev/shm/kestrel_swc"
STALE = 2.0        # s: ignore the file if the running program stopped updating it
SETTLE = 0.6       # s: switch must sit in one position this long (flipping up<->down passes middle)


def wanted(pwm):
    if 1300 <= pwm <= 1700:
        return "turret"
    if pwm > 1700:
        return "follow"
    return None        # up (Position) or no RC signal (0): leave things as they are


def active(unit):
    return subprocess.run(["systemctl", "is-active", "--quiet", unit]).returncode == 0


def main():
    candidate, since = None, 0.0
    while True:
        time.sleep(0.2)
        try:
            if time.time() - os.path.getmtime(SWC_FILE) > STALE:
                candidate = None
                continue
            with open(SWC_FILE) as f:
                want = wanted(int(f.read().strip() or 0))
        except (OSError, ValueError):
            candidate = None
            continue
        if want != candidate:
            candidate, since = want, time.time()
            continue
        if want is None or time.time() - since < SETTLE or active(want):
            continue
        other = "follow" if want == "turret" else "turret"
        print(f"SwC -> {want}: stopping {other}, starting {want}", flush=True)
        subprocess.run(["systemctl", "stop", other])
        subprocess.run(["systemctl", "start", want])
        candidate = None
        time.sleep(3)    # the file goes stale until the new program is up; don't act on the old value


if __name__ == "__main__":
    main()
