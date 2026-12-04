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


def box_cut_off(y, h, image_h, margin=0.03):
    """True if the box touches the top or bottom of the image (within margin x height): the person's
    head or feet are out of view, so their box is shorter than they are. YOLO boxes often stop a few
    pixels short of the edge even when the feet are cut off, hence the margin."""
    m = margin * image_h
    return y <= m or y + h >= image_h - m


def cut_off_range(alt_m, tilt_deg, image_h, focal, margin=0.03):
    """Distance inside which a standing person's feet leave the bottom of the image: the camera is
    alt_m above the ground, tilted down tilt_deg. Someone whose feet are cut off is closer than this
    (their box-height distance guess reads too far then). None if it can't be worked out."""
    if alt_m is None or alt_m < 0.5:
        return None
    down = math.radians(tilt_deg) + math.atan((image_h / 2 - margin * image_h) / focal)
    return alt_m / math.tan(down) if down > 0.01 else None


def estimate_range(box_h_px, focal, person_h=PERSON_HEIGHT_M):
    """Rough distance (m) to a standing person from their box height.
    Off by ~20% for tall/short people; reads too far for someone sitting or crouching."""
    return person_h * focal / max(box_h_px, 1.0)


def follow_speed(range_m, err, want_m=4.0, gain=1.0, max_fwd=1.5, max_back=1.2,
                 deadband_m=0.3, clipped=False, person_speed=0.0):
    """Follow mode: forward speed in m/s (negative = back off) to keep the person want_m away.
      * no movement within +-deadband_m of want_m (no creeping back and forth)
      * slows down the further off-centre the person is (turn to face them first),
        stopping completely at +-0.5 offset, so it never flies off sideways
      * clipped=True (box cut off by the top/bottom of the image): the range guess is useless (from
        above, the visible part of someone walking closer gets SHORTER as their feet leave the frame),
        but it means they're close, so back away at max_back until the whole person is in view again.
        (turret.py uses FollowController, which eases back more gently; this is the simple version.)
      * person_speed (from RangeTracker): match a person walking away/toward us instead of trailing"""
    d = range_m - want_m
    v = 0.0 if abs(d) <= deadband_m else gain * (d - math.copysign(deadband_m, d))
    v += person_speed
    if clipped:
        return -max_back
    if abs(v) < 0.05:
        return 0.0
    v *= max(0.0, 1.0 - abs(err) / 0.5)
    return clamp(v, -max_back, max_fwd)


class FollowController:
    """Follow mode that mostly just turns: it only flies when it has to.

    While the person is inside the comfort band (want_m +- band_m, e.g. 4-6 m: in spray range)
    it holds its spot and only turns. It starts flying when they are about to leave the band
    (`lookahead` s ahead at their walking speed) or come so close
    their box is cut off), flies until they're back near want_m and walking speed is matched,
    then stops again. Speed changes are ramped (accel m/s^2), so it never lurches: every lurch
    tilts the drone, which shakes the camera and the aim. It also brakes early: never faster
    than it can stop from (at `accel`) by the time it reaches want_m, so it glides in, no overshoot.
    A box cut off by the image edge only counts after `cut_off_s` seconds in a row (ignores a
    single-frame glitch).
    update() returns forward speed in m/s (negative = backing off)."""

    def __init__(self, want_m=5.0, band_m=1.0, gain=1.0, max_fwd=1.5, max_back=1.2, accel=1.0, lookahead=1.0,
                 smooth=0.2, cut_off_s=0.2, clock=time.monotonic):
        self.cut_off_s, self.cut_since, self.lookahead = cut_off_s, None, lookahead
        self.want, self.band, self.gain = want_m, band_m, gain
        self.max_fwd, self.max_back, self.accel, self.smooth, self.clock = max_fwd, max_back, accel, smooth, clock
        self.moving = False
        self.v = 0.0
        self.range = None
        self.t_prev = None

    def update(self, range_m, err=0.0, clipped=False, person_speed=0.0):
        """range_m: distance guess, or None if the person is lost (then it slows to a stop, quicker)."""
        now = self.clock()
        dt = 0.1 if self.t_prev is None else clamp(now - self.t_prev, 0.0, 0.5)
        self.t_prev = now
        if range_m is None:
            self.range, self.moving = None, False
            return self._ramp(0.0, dt, 3 * self.accel)
        k = dt / (self.smooth + dt) if self.range is not None else 1.0
        self.range = range_m if self.range is None else self.range + k * (range_m - self.range)
        r = self.range
        if clipped:
            self.cut_since = now if self.cut_since is None else self.cut_since
            clipped = now - self.cut_since >= self.cut_off_s
        else:
            self.cut_since = None
        ahead = r + person_speed * self.lookahead      # where they'll be in a moment: start early, not late
        if not self.moving and (clipped or abs(ahead - self.want) > self.band):
            self.moving = True
        if self.moving and not clipped and abs(r - self.want) < 0.4 and abs(person_speed) < 0.3:
            self.moving = False
        target = 0.0
        if self.moving:
            d = r - self.want
            closing = min(self.gain * abs(d), math.sqrt(2 * 0.8 * self.accel * abs(d)))   # brake in time
            target = person_speed + math.copysign(closing, d)
            target *= max(0.0, 1.0 - abs(err) / 0.5)           # turn to face them first
            if clipped:      # feet out of view: they're close; ease back (faster if they walk at us)
                target = min(target, -0.5 + min(person_speed, 0.0))
            target = clamp(target, -self.max_back, self.max_fwd)
        return self._ramp(target, dt, self.accel)

    def _ramp(self, target, dt, accel):
        step = accel * dt
        self.v += clamp(target - self.v, -step, step)
        if abs(self.v) < 0.03 and target == 0.0:
            self.v = 0.0
        return self.v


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


def _wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class YawTracker:
    """Turn rate (deg/s, + = right) that keeps a moving person centred.

    The P controller alone (yaw_rate_deg) only turns while the person is off-centre, so it always
    trails someone walking: the error is what makes it turn. This uses the person's momentum:
      * feed-forward: it measures how fast the person moves around the drone (drone heading +
        where they are in the image) and turns at that rate too
      * lead: it aims where they will be `lead` seconds from now (camera + YOLO + Pixhawk delay,
        ~0.2 s on a Pi 4), not where the last frame saw them
    Cheap: a few multiplications per frame.
      ff        how much of the measured rate to use (0 = plain P controller, no prediction)
      smooth    seconds of smoothing on the measured rate (YOLO boxes jitter)
      hfov_deg  camera horizontal field of view (to turn degrees into image offset)
      max_accel deg/s^2: how fast the turn rate may change (no twitching from box jitter)
    Needs the drone's heading; without one (dry run) it is the plain P controller.
    Starts over when the target is lost or jumps (a different person)."""

    def __init__(self, gain=40.0, max_rate=30.0, deadband=0.05, ff=1.0, smooth=0.3, lead=0.2,
                 hfov_deg=54.0, jump_deg=15.0, max_accel=120.0, clock=time.monotonic):
        self.max_accel = max_accel
        self.gain, self.max_rate, self.deadband = gain, max_rate, deadband
        self.ff, self.smooth, self.lead, self.jump_deg, self.clock = ff, smooth, lead, jump_deg, clock
        self.deg_to_err = 1.0 / (hfov_deg / 2)   # ~offset per degree (exact at the centre would be tan-based)
        self.predicted_err = None      # where the person will be (offset) after `lead` s
        self.reset()

    def reset(self):
        self.prev, self.t_prev, self.rate, self.n, self.out = None, 0.0, 0.0, 0, 0.0

    def update(self, err, bearing_deg, heading_deg=None):
        """err: offset from crosshair (-1..1). bearing_deg: person's angle off the camera centre
        line. heading_deg: drone heading from the Pixhawk, or None."""
        now = self.clock()
        self.predicted_err = err
        if heading_deg is None or self.ff <= 0:
            self.reset()
            return yaw_rate_deg(err, self.gain, self.max_rate, self.deadband)
        world = heading_deg + bearing_deg
        dt = now - self.t_prev
        if self.prev is None or dt > 0.5 or dt <= 0 or abs(_wrap_deg(world - self.prev)) > self.jump_deg:
            self.rate, self.n = 0.0, 0           # new or lost target: no history yet
        else:
            k = dt / (self.smooth + dt)
            self.rate += k * (_wrap_deg(world - self.prev) / dt - self.rate)
            self.n += 1
        self.prev, self.t_prev = world, now
        ff = self.ff * self.rate if self.n >= 2 and abs(self.rate) > 2.0 else 0.0   # < 2 deg/s: box jitter
        # predict the offset `lead` s ahead: the person drifts across the image at their rate minus
        # our own turn rate (what we commanded last frame)
        if self.n >= 2:
            self.predicted_err = err + (self.ff * self.rate - self.out) * self.lead * self.deg_to_err
        p = yaw_rate_deg(self.predicted_err, self.gain, self.max_rate, self.deadband)
        want = clamp(p + ff, -self.max_rate, self.max_rate)
        step = self.max_accel * clamp(dt, 0.0, 0.2) if self.n >= 1 else abs(want - self.out)
        self.out += clamp(want - self.out, -step, step)
        return self.out


class RangeTracker:
    """Follow mode with momentum: how fast the person is walking toward (-) or away from (+)
    the drone, from how their distance changes plus how fast the drone itself is moving.
    update() returns that speed (m/s), smoothed; 0 until it has a few frames."""

    def __init__(self, smooth=0.6, clock=time.monotonic):
        self.smooth, self.clock = smooth, clock
        self.reset()

    def reset(self):
        self.prev, self.t_prev, self.speed, self.n = None, 0.0, 0.0, 0

    def update(self, range_m, own_fwd):
        """range_m: distance guess this frame. own_fwd: the drone's actual speed toward them (m/s)."""
        now = self.clock()
        dt = now - self.t_prev
        if self.prev is None or dt > 0.5 or dt <= 0 or abs(range_m - self.prev) > 2.0:
            self.speed, self.n = 0.0, 0
        else:
            k = dt / (self.smooth + dt)
            self.speed += k * ((range_m - self.prev) / dt + own_fwd - self.speed)
            self.n += 1
        self.prev, self.t_prev = range_m, now
        return self.speed if self.n >= 3 else 0.0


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
