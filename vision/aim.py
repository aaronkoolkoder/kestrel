"""Turret aiming math and the fire rule. Pure Python (no camera, drone or GPIO),
so it can be unit-tested anywhere:  python3 -m unittest tests/test_aim.py
"""
import math
import time

PERSON_HEIGHT_M = 1.7   # used to guess distance from box height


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


def focal_px(image_w, hfov_deg):
    """Camera focal length in pixels, from the horizontal field of view (OV5647 ~54 deg)."""
    return (image_w / 2) / math.tan(math.radians(hfov_deg) / 2)


def bearing_rad(box_cx, image_w, focal):
    """Angle from the camera's centre line to a point in the image, radians (+ = right)."""
    return math.atan((box_cx - image_w / 2) / focal)


def estimate_range(box_h_px, focal, person_h=PERSON_HEIGHT_M):
    """Rough distance (m) to a standing person from their box height.
    Off by ~20% for tall/short people; reads too far for someone sitting or crouching."""
    return person_h * focal / max(box_h_px, 1.0)


def follow_speed(range_m, err, want_m=4.0, gain=1.0, max_fwd=1.5, max_back=0.7,
                 deadband_m=0.3, clipped=False):
    """Follow mode: forward speed in m/s (negative = back off) to keep the person want_m away.
      * no movement within +-deadband_m of want_m (no creeping back and forth)
      * slows down the further off-centre the person is (turn to face them first),
        stopping completely at +-0.5 offset, so it never flies off sideways
      * clipped=True (box cut off by the top/bottom of the image): the range guess reads
        too far, so never move closer, only back off or hold"""
    d = range_m - want_m
    if abs(d) <= deadband_m:
        return 0.0
    v = gain * (d - math.copysign(deadband_m, d))
    if clipped:
        v = min(v, 0.0)
    v *= max(0.0, 1.0 - abs(err) / 0.5)
    return clamp(v, -max_back, max_fwd)


def leash(vn, ve, n, e, home_n, home_e, radius):
    """Keep the drone within `radius` metres (horizontally) of home: at the edge, drop the
    part of the velocity (north, east m/s) that points further out. Moving back in is fine."""
    dn, de = n - home_n, e - home_e
    r = math.hypot(dn, de)
    if r < radius or r == 0.0:
        return vn, ve
    out = (vn * dn + ve * de) / r
    if out <= 0.0:
        return vn, ve
    return vn - out * dn / r, ve - out * de / r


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
