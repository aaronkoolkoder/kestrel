"""Turret aiming math and the fire rule. Pure Python (no camera, drone or GPIO),
so it can be unit-tested anywhere:  python3 -m unittest tests/test_aim.py
"""
import time


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def offset(box_cx, image_w, aim_x=0.0):
    """Horizontal error of the target from the crosshair.
    -1 = far left edge, +1 = far right edge, 0 = on the crosshair.
    aim_x shifts the crosshair (e.g. +0.03 if the nozzle hits a bit right of centre)."""
    return (box_cx - image_w / 2) / (image_w / 2) - aim_x


def yaw_rate_deg(err, gain=40.0, max_rate=30.0, deadband=0.05):
    """P controller: offset -> yaw rate in deg/s (positive = turn right / clockwise)."""
    if abs(err) <= deadband:
        return 0.0
    return clamp(gain * err, -max_rate, max_rate)


def _area(b):
    return b[2] * b[3]


def _iou(a, b):
    ix = max(0.0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = _area(a) + _area(b) - inter
    return inter / union if union > 0 else 0.0


def pick_target(targets, prev=None, switch_ratio=1.3, min_iou=0.3):
    """Pick the nearest person (biggest box), but stay on the one we were tracking
    unless someone else is clearly nearer (box area > switch_ratio x ours).
    Stops the drone twitching between two people at about the same distance.
    targets: list of (x, y, w, h, ...). prev: the box picked last frame, or None."""
    if not targets:
        return None
    nearest = max(targets, key=_area)
    if prev is None:
        return nearest
    same = max(targets, key=lambda t: _iou(t, prev))
    if _iou(same, prev) < min_iou:
        return nearest                      # lost the old one: take the nearest
    return nearest if _area(nearest) > switch_ratio * _area(same) else same


class FireRule:
    """Decides when to fire a water burst.

    Fires only when ALL of these hold:
      * allowed is True (the caller's safety gate: --fire given, OFFBOARD, armed...)
      * the target has been within +-tolerance of the crosshair for `frames` frames in a row
      * the target box is at least `min_height` of the image height (close enough to hit)
      * `cooldown` seconds have passed since the last burst
      * fewer than `max_bursts` bursts so far (tank has limited water)
    """

    def __init__(self, tolerance=0.05, frames=5, min_height=0.0, cooldown=1.5, max_bursts=20,
                 clock=time.monotonic):
        self.tolerance, self.frames, self.min_height = tolerance, frames, min_height
        self.cooldown, self.max_bursts = cooldown, max_bursts
        self.clock = clock
        self.streak = 0
        self.bursts = 0
        self.last_fire = -1e9

    def update(self, err, box_height_frac, allowed):
        """Call once per frame. err=None means no target. Returns True if it should fire now."""
        on_target = (err is not None and abs(err) <= self.tolerance
                     and box_height_frac >= self.min_height)
        self.streak = self.streak + 1 if on_target else 0
        if not allowed or self.streak < self.frames:
            return False
        if self.bursts >= self.max_bursts or self.clock() - self.last_fire < self.cooldown:
            return False
        self.bursts += 1
        self.last_fire = self.clock()
        self.streak = 0
        return True

    def status(self):
        if self.bursts >= self.max_bursts:
            return "EMPTY (burst limit)"
        return f"lock {min(self.streak, self.frames)}/{self.frames}  bursts {self.bursts}/{self.max_bursts}"
