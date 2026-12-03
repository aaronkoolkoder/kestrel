#!/usr/bin/env python3
"""Water pump on a GPIO pin through a logic-level N-MOSFET (low-side switch).

Wiring (MOSFET legs, text facing you: Gate, Drain, Source):
  Pi pin 12 (GPIO18) -> 180 ohm -> Gate        Gate -> 15k ohm -> ground
  Source -> 14500 battery minus AND Pi GND (pin 20)
  Drain  -> pump minus      14500 plus -> pump plus (never to the Pi)
  Schottky diode across the pump, stripe toward plus

Bench test (no MOSFET yet? put an LED + 180 ohm from GPIO18 to GND instead):
  python3 flight/pump.py                 # 3 bursts of 0.3 s, 1 s apart
  python3 flight/pump.py --burst 0.5 --count 1
  python3 flight/pump.py --fake          # no GPIO, just prints (works on any computer)
"""
import argparse
import atexit
import threading
import time


class Pump:
    """Fires timed bursts on a background thread so the camera loop never blocks.
    The pump is always switched off: after each burst, on close(), and at exit."""

    def __init__(self, pin=18, fake=False, log=print):
        self.log = log
        self.fake = fake
        self.dev = None
        if not fake:
            from gpiozero import OutputDevice
            self.dev = OutputDevice(pin, active_high=True, initial_value=False)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._busy = False
        self.pin = pin
        atexit.register(self.close)

    def _set(self, on):
        dev = self.dev
        if dev is None or (on and self._stop.is_set()):
            return
        try:
            dev.on() if on else dev.off()
        except Exception:
            pass  # device already closed by close()

    def burst(self, seconds=0.3):
        """Start a burst. Returns False if one is already running."""
        with self._lock:
            if self._busy or self._stop.is_set():
                return False
            self._busy = True
        threading.Thread(target=self._run, args=(seconds,), daemon=True).start()
        return True

    def _run(self, seconds):
        try:
            self.log(f"PUMP ON  ({seconds:.2f} s){' [fake]' if self.fake else ''}")
            self._set(True)
            self._stop.wait(seconds)   # returns early if close() is called
        finally:
            self._set(False)
            self.log("PUMP OFF")
            with self._lock:
                self._busy = False

    def busy(self):
        return self._busy

    def close(self):
        self._stop.set()
        self._set(False)
        if self.dev is not None:
            self.dev.close()
            self.dev = None


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pin", type=int, default=18, help="BCM GPIO number (18 = physical pin 12)")
    ap.add_argument("--burst", type=float, default=0.3, help="seconds per burst")
    ap.add_argument("--count", type=int, default=3)
    ap.add_argument("--gap", type=float, default=1.0, help="seconds between bursts")
    ap.add_argument("--fake", action="store_true", help="no GPIO, just print")
    a = ap.parse_args()
    if a.burst > 2:
        raise SystemExit("Bursts over 2 s are not allowed (protects the pump and MOSFET).")
    pump = Pump(a.pin, fake=a.fake)
    try:
        for i in range(a.count):
            pump.burst(a.burst)
            time.sleep(a.burst + a.gap)
    except KeyboardInterrupt:
        pass
    finally:
        pump.close()
        print("Done, pump off.")
