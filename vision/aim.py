"""Turret aiming math and the fire rule. Pure Python (no camera, drone or GPIO),
so it can be unit-tested anywhere:  python3 -m unittest tests/test_aim.py
"""
import math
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


HFOV_DEG = 90.0          # the drone's wide-angle OV5647 (sold as "120 deg"), measured with calibrate_lens.py
FACE_WIDTH_M = 0.16      # typical adult face width (YuNet box)


def wrap_deg(a):
    """Angle to -180..180 degrees."""
    return (a + 180.0) % 360.0 - 180.0


def bearing_deg(err, hfov_deg=HFOV_DEG):
    """Image offset (-1 left edge .. +1 right edge) -> degrees off the camera axis."""
    return math.degrees(math.atan(err * math.tan(math.radians(hfov_deg) / 2)))


def face_frac(dist, hfov_deg=HFOV_DEG, face_w=FACE_WIDTH_M):
    """Width of a face `dist` m away, as a fraction of the image width (undoes face_distance)."""
    return face_w / (2 * dist * math.tan(math.radians(hfov_deg) / 2))


def face_distance(face_frac, hfov_deg=HFOV_DEG, face_w=FACE_WIDTH_M):
    """Face box width as a fraction of image width -> distance to the face in metres.
    (0.12 -> 1.3 m, 0.06 -> 2.7 m, 0.03 -> 5.3 m with the OV5647.)"""
    return face_w / (2 * max(face_frac, 1e-3) * math.tan(math.radians(hfov_deg) / 2))


def face_height(dist, err_x, err_y, tilt=0.0, roll=0.0, pitch=0.0, hfov_deg=HFOV_DEG, aspect=0.75):
    """How far the face is above (+) or below (-) the camera, in metres.
    err_x, err_y: its place in the image (-1..1, right and down positive). tilt: how far the camera
    points down from level on the drone; roll, pitch: the drone's own (nose up positive). Degrees."""
    k = math.tan(math.radians(hfov_deg) / 2)
    t, r, p = (math.radians(x) for x in (tilt, roll, pitch))
    u, v = err_x * k, err_y * k * aspect                         # right, down per metre along the lens
    fwd, down = math.cos(t) - v * math.sin(t), math.sin(t) + v * math.cos(t)
    side, low = u * math.cos(r) - down * math.sin(r), u * math.sin(r) + down * math.cos(r)
    return -dist * (low * math.cos(p) - fwd * math.sin(p)) / math.hypot(fwd * math.cos(p) + low * math.sin(p), side)


class HeightKeeper:
    """Climb speed that keeps the drone's height. Asking PX4 for "no climb" alone lets it drift.

    Holds the height it had when it took over. With face=True it moves to `above` m above the
    face instead, slowly, and never by itself below `lo` or above `hi` m from the take-off point;
    while no face is seen it holds. The pilot's throttle moves the height, and the drone keeps
    the new one (face mode: the new distance above the face).

      update(height, ground, pilot, face_up, now) -> m/s down (+) or up (-)
    height, ground: up from any fixed level (height None = unknown, starts again).
    pilot: m/s the throttle asks for, down positive. face_up: from face_height(), or None."""

    def __init__(self, face=False, above=0.5, lo=1.5, hi=3.0, max_rate=0.3, gain=0.8):
        self.face_mode, self.default = face, (above, lo, hi)
        self.max_rate, self.gain = max_rate, gain
        self.target = None

    def update(self, height, ground, pilot, face_up, now):
        if height is None:
            self.target = None
            return 0.0
        if self.target is None:
            self.target, self.t, self.face, self.seen, self.settle = height, now, None, -1e9, -1e9
            self.above, self.lo, self.hi = self.default
        dt, self.t = min(0.3, now - self.t), now
        if face_up is not None:
            new = height + face_up
            stale = self.face is None or now - self.seen > 3
            self.face = new if stale else self.face + (new - self.face) * dt / (0.7 + dt)
            self.seen = now
        if pilot:
            self.settle = now + 0.6                              # let it stop before holding there
        if now < self.settle:
            self.target = height
            self.lo, self.hi = min(self.lo, height - ground), max(self.hi, height - ground)
            if self.face is not None:
                self.above = height - self.face
            return pilot
        if self.face_mode and now - self.seen < 0.5:
            want = clamp(self.face + self.above, ground + self.lo, ground + self.hi)
            if abs(want - self.target) > 0.1:
                self.target += clamp(want - self.target, -self.max_rate * dt, self.max_rate * dt)
        self.target = clamp(self.target, height - 0.5, height + 0.5)
        return -clamp(self.gain * (self.target - height), -self.max_rate, self.max_rate)


class DistanceKeeper:
    """Forward speed that keeps the set distance from the face: P + I + D on the gap.

      update(gap, facing, dt) -> m/s forward (-: back)     gap = face distance - set distance

    P alone trails a walking person: to fly at their speed v it stays v / fwd_gain m too far.
    I (fwd_i, m/s per metre-second too far) builds up while they keep walking away, so it catches
    up. It only builds while the gap is beyond the deadband, never adds more than max_fwd, and is
    cleared once the drone is closer than the set distance, isn't facing them or has no face.
    D (fwd_d, m/s per m/s the gap changes, smoothed) brakes as soon as the gap closes, e.g. when
    they stop. Near them it never flies faster than it can stop `room` m inside the set distance:
    1.0 m/s there, the full 1.5 m/s from 0.35 m further (seeing late and braking from 1.5 m/s
    takes about 1 m in the simulator). Backing off is at most max_back (the camera can't see behind).
    """

    def __init__(self, fwd_gain=1.0, fwd_i=0.0, max_fwd=1.5, max_back=0.5, deadband=0.15, fwd_d=0.0,
                 room=0.7, brake=0.7):
        self.fwd_gain, self.fwd_i, self.fwd_d = fwd_gain, fwd_i, fwd_d
        self.max_fwd, self.max_back, self.deadband = max_fwd, max_back, deadband
        self.room, self.brake = room, brake
        self.reset()

    def reset(self):
        self.integral = 0.0       # metre-seconds too far
        self.rate = 0.0           # m/s the gap is growing (smoothed)
        self.prev = None

    def update(self, gap, facing, dt):
        if gap is None or not facing:
            self.reset()
            return 0.0
        if self.prev is not None and dt > 0:
            self.rate += 0.3 * ((gap - self.prev) / max(dt, 1 / 30) - self.rate)
        self.prev = gap
        if gap < 0:
            self.integral = 0.0
        elif gap > self.deadband and self.fwd_i > 0:
            self.integral = min(self.integral + gap * clamp(dt, 0.0, 0.2), self.max_fwd / self.fwd_i)
        p = self.fwd_gain * gap if abs(gap) > self.deadband else 0.0
        top = min(self.max_fwd, max(0.0, gap + self.room) / self.brake)
        return clamp(p + self.fwd_i * self.integral + self.fwd_d * self.rate, -self.max_back, top)


class HeadingTracker:
    """Turns the drone to face a target by COMPASS HEADING instead of steering by the image alone.

    Each detection gives the target's heading = the drone's heading when the frame was taken
    + the target's angle in the image. The turn rate is then worked out from the drone's
    CURRENT heading, so the ~0.1 s camera + detector delay no longer makes it overshoot.
    It also estimates how fast the target is moving round the drone and turns at that rate
    too (feed-forward), so a walking person is tracked without trailing behind.
    Target lost: keeps turning the way it was going for `search` seconds, then stops.

      update(bearing, heading_at_frame, heading_now, t_frame, now) -> yaw rate deg/s (+ = right)
    """

    def __init__(self, gain=1.5, max_rate=45.0, deadband=0.5, search=1.5, smoothing=0.3):
        self.gain, self.max_rate, self.deadband = gain, max_rate, deadband
        self.search, self.smoothing = search, smoothing
        self.target = None        # target heading (deg) at time t_seen
        self.t_seen = None        # when the frame that last showed the target was taken
        self.rate = 0.0           # target's movement round the drone, deg/s

    def lost_for(self, now):
        return None if self.t_seen is None else now - self.t_seen

    def update(self, bearing, heading_at_frame, heading_now, t_frame, now):
        if bearing is not None:
            seen = heading_at_frame + bearing
            inst = None
            if self.target is not None and 0 < t_frame - self.t_seen < 0.5:
                inst = wrap_deg(seen - self.target) / (t_frame - self.t_seen)
            if inst is not None and abs(inst) <= 2 * self.max_rate:     # (noisy, so allow 2x)
                inst = clamp(inst, -self.max_rate, self.max_rate)
                self.rate += self.smoothing * (inst - self.rate)
            else:
                self.rate = 0.0   # new target, back after a gap, or a jump no person could make
            self.target, self.t_seen = seen, t_frame
        elif self.target is None or now - self.t_seen > self.search:
            self.target, self.t_seen, self.rate = None, None, 0.0
            return 0.0
        predicted = self.target + self.rate * (now - self.t_seen)
        err = wrap_deg(predicted - heading_now)
        if abs(err) <= self.deadband and abs(self.rate) < 2.0:
            return 0.0
        return clamp(self.rate + self.gain * err, -self.max_rate, self.max_rate)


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
    """Decides when the pump runs. Call update() once per frame.

    Starts spraying when ALL of these hold:
      * allowed is True (the caller's safety gate: --fire given, OFFBOARD, armed...)
      * the target has been within +-tolerance of the crosshair for `frames` frames. Up to
        `forgive` frames in a row without any target are skipped (in flight the face drops out
        for a frame now and then); a target that's off-centre or out of range starts it again
      * the target box is at least `min_height` of the image height (close enough to hit)
      * in_range is True (the caller's distance check, e.g. turret.py --max-range)
      * less than `max_total` seconds sprayed so far (the tank is empty by then)
    Then keeps spraying until the target has been off for `grace` seconds, or at once when
    not allowed. After `max_on` seconds without a break the pump rests for `rest` seconds.
    """

    def __init__(self, tolerance=0.05, frames=5, min_height=0.0, grace=0.3, max_on=10.0, rest=1.5,
                 max_total=30.0, forgive=2, clock=time.monotonic):
        self.tolerance, self.frames, self.min_height = tolerance, frames, min_height
        self.grace, self.max_on, self.rest, self.max_total = grace, max_on, rest, max_total
        self.forgive = forgive
        self.clock = clock
        self.streak = self.misses = 0  # good frames so far, frames without a target since the last one
        self.on = False
        self.total = 0.0               # seconds sprayed
        self.started = self.seen = self.last = 0.0
        self.rest_until = -1e9

    def update(self, err, box_height_frac, allowed, in_range=True):
        """err=None means no target. Returns True while the pump should run."""
        now = self.clock()
        on_target = (err is not None and abs(err) <= self.tolerance
                     and box_height_frac >= self.min_height and in_range)
        self.misses = self.misses + 1 if err is None else 0
        if on_target:
            self.streak += 1
        elif err is not None or self.misses > self.forgive:
            self.streak = 0
        if self.on:
            self.total += now - self.last
            if on_target:
                self.seen = now
            if now - self.started >= self.max_on:
                self.rest_until = now + self.rest
            if not allowed or now - self.seen > self.grace or now < self.rest_until or self.total >= self.max_total:
                self.on, self.streak = False, 0
        elif allowed and on_target and self.streak >= self.frames and now >= self.rest_until and self.total < self.max_total:
            self.on, self.started, self.seen = True, now, now
        self.last = now
        return self.on

    def status(self):
        if self.total >= self.max_total:
            return "EMPTY (spray limit)"
        return f"lock {min(self.streak, self.frames)}/{self.frames}  sprayed {self.total:.1f}/{self.max_total:g} s"
