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
    """Runs the pump for a set time on a background thread so the camera loop never blocks.
    burst(s) runs it once. spray(s) keeps it running for another s seconds from now: called
    every frame it sprays without a break, and it stops by itself if the caller hangs.
    The pump is always switched off: when the time is up, on stop(), on close(), and at exit."""

    def __init__(self, pin=18, fake=False, log=print):
        self.log = log
        self.fake = fake
        self.dev = None
        if not fake:
            from gpiozero import OutputDevice
            self.dev = OutputDevice(pin, active_high=True, initial_value=False)
        self._change = threading.Condition()
        self._until = 0.0             # time.monotonic() when the pump goes off
        self._busy = self._closed = False
        self.pin = pin
        atexit.register(self.close)

    def _set(self, on):
        dev = self.dev
        if dev is None or (on and self._closed):
            return
        try:
            dev.on() if on else dev.off()
        except Exception:
            pass  # device already closed by close()

    def burst(self, seconds=0.3):
        """Run once for this long. Returns False if the pump is already running."""
        return False if self._busy else self.spray(seconds)

    def spray(self, seconds=0.3):
        """Start the pump, or keep it running, until `seconds` from now."""
        with self._change:
            if self._closed:
                return False
            self._until = time.monotonic() + seconds
            if not self._busy:
                self._busy = True
                threading.Thread(target=self._run, daemon=True).start()
        return True

    def stop(self):
        """Switch off now."""
        with self._change:
            self._until = 0.0
            self._change.notify_all()

    def _run(self):
        t0 = time.monotonic()
        self.log(f"PUMP ON{' [fake]' if self.fake else ''}")
        with self._change:
            try:
                if self._until > time.monotonic():
                    self._set(True)
                while (left := self._until - time.monotonic()) > 0:
                    self._change.wait(left)
            finally:
                self._set(False)
                self._busy = False
        self.log(f"PUMP OFF ({time.monotonic() - t0:.2f} s)")

    def busy(self):
        return self._busy

    def close(self):
        self._closed = True
        self._set(False)
        self.stop()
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
