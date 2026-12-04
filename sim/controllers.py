"""Experimental aiming controllers to try in the sim before changing Kestrel.

Each one is a drop-in replacement for Kestrel's aim.yaw_rate_deg(err, gain, max_rate, deadband),
which turret.py calls once per frame while it has a target. turret_sim.py swaps it in with
--controller pi. Once one proves itself here, port it into vision/aim.py.
"""
import time


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PIController:
    """P + I yaw controller.

    Kestrel's P controller only turns while the person is off-centre, so a walking person
    always stays a few degrees ahead (the error is what makes it turn). The I term adds up
    error over time and keeps turning at the person's walking rate, so the error goes to ~0.

      ki         deg/s added per second spent at full offset (1.0 = image edge)
      leak       per second: I term fades this fast when the person is centred
                 (stops it overshooting after they stop walking)
      reset_gap  seconds without a target that count as "lost": I term starts over
    The deadband applies to the P term only; the I term keeps the drone turning smoothly
    through the centre instead of stopping and restarting.
    """

    def __init__(self, ki=25.0, leak=0.3, reset_gap=0.5, clock=time.monotonic):
        self.ki, self.leak, self.reset_gap, self.clock = ki, leak, reset_gap, clock
        self.i = 0.0
        self.last = None

    def __call__(self, err, gain=40.0, max_rate=30.0, deadband=0.05):
        now = self.clock()
        if self.last is None or now - self.last > self.reset_gap:
            self.i = 0.0                       # new target (or lost one): no memory
            dt = 0.0
        else:
            dt = min(now - self.last, 0.2)
        self.last = now

        p = 0.0 if abs(err) <= deadband else gain * err
        self.i += self.ki * err * dt
        if abs(err) <= deadband:
            self.i *= max(0.0, 1.0 - self.leak * dt)
        self.i = clamp(self.i, -max_rate, max_rate)   # anti-windup
        out = clamp(p + self.i, -max_rate, max_rate)
        return out


def make(name, ki=25.0, leak=0.3):
    if name == "p":
        return None          # keep Kestrel's own
    if name == "pi":
        return PIController(ki=ki, leak=leak)
    raise SystemExit(f"unknown controller '{name}' (p, pi)")
