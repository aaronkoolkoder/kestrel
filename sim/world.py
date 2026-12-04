"""The virtual world: where people are (scenarios) and what the drone's camera sees (renderer).

Coordinates are PX4 local NED, metres: north, east, down (down is negative above the ground).
The origin is where the drone took off. Yaw is radians clockwise from north.
"""
import glob
import math
import os

import cv2
import numpy as np

PERSON_HEIGHT = 1.75  # metres


# ---------------------------------------------------------------- people
class Person:
    def __init__(self, name, path, shirt, pants, skin=(140, 175, 225), hair=(35, 45, 60)):
        self.name = name
        self.path = path            # function t -> (north, east) in metres
        self.shirt, self.pants, self.skin, self.hair = shirt, pants, skin, hair
        self.sprite = None          # optional RGBA cutout photo (people/*.png)

    def position(self, t):
        return self.path(t)

    def speed(self, t, dt=0.1):
        (n0, e0), (n1, e1) = self.path(t), self.path(t + dt)
        return math.hypot(n1 - n0, e1 - e0) / dt


def polar(r, bearing_deg):
    b = math.radians(bearing_deg)
    return r * math.cos(b), r * math.sin(b)


SCENARIOS = {
    "static": "One person standing still 6 m away (in spray range), 15 deg right of the start heading.",
    "walk": "One person 10 m away pacing left and right (+-35 deg, peak ~7 deg/s). Default.",
    "two": "Person A stands at 9 m; person B walks in from 16 m to 6 m. The turret should switch to B.",
    "cross": "Two people walk back and forth across in front of the drone (11 m and 14 m), passing each other.",
    "orbit": "One person walks a full circle around the drone at 10 m (~6 deg/s). Hard mode.",
    "lead": "One person starts 9 m away and walks a loop up to 16 m from the start (1 m/s), "
            "pausing at the corners. Out of spray range unless the drone follows (--follow).",
}


def route(points, speed, pause=0.0):
    """Path that walks the closed loop of (north, east) points at `speed` m/s,
    standing still for `pause` seconds at each point."""
    legs = []
    for i in range(len(points)):
        (n0, e0), (n1, e1) = points[i], points[(i + 1) % len(points)]
        legs.append((n0, e0, n1, e1, math.hypot(n1 - n0, e1 - e0) / speed))
    total = sum(leg[4] + pause for leg in legs)

    def path(t):
        t %= total
        for n0, e0, n1, e1, dur in legs:
            if t < pause:
                return n0, e0
            t -= pause
            if t < dur:
                k = t / dur
                return n0 + (n1 - n0) * k, e0 + (e1 - e0) * k
            t -= dur
        return points[0]
    return path


def make_people(scenario):
    if scenario == "static":
        return [Person("A", lambda t: polar(6, 15), (60, 60, 200), (90, 60, 40))]
    if scenario == "walk":
        return [Person("A", lambda t: polar(10, 35 * math.sin(2 * math.pi * t / 30)),
                       (60, 60, 200), (90, 60, 40))]
    if scenario == "two":
        def b_path(t):
            r = max(6.0, 16.0 - 0.4 * max(0.0, t - 20))   # waits 20 s, then walks closer
            return polar(r, 18)
        return [Person("A", lambda t: polar(9, -12), (60, 60, 200), (90, 60, 40)),
                Person("B", b_path, (40, 170, 230), (50, 50, 50), skin=(90, 120, 170), hair=(20, 20, 20))]
    if scenario == "cross":
        def walker(start_e, v, n):
            """Walks 24 m across, turns around, walks back (start_e is one end)."""
            span = 24.0

            def path(t):
                d = (abs(v) * t) % (2 * span)
                d = d if d < span else 2 * span - d
                return n, start_e + (d if v > 0 else -d)
            return path
        return [Person("A", walker(-12, 0.9, 11), (60, 60, 200), (90, 60, 40)),
                Person("B", walker(12, -0.7, 14), (40, 170, 230), (50, 50, 50), skin=(90, 120, 170))]
    if scenario == "orbit":
        return [Person("A", lambda t: polar(10, 6 * t), (60, 60, 200), (90, 60, 40))]
    if scenario == "lead":
        loop = [(9, 0), (15, 5), (12, 12), (3, 10), (-2, 3)]
        return [Person("A", route(loop, 1.0, pause=3.0), (60, 60, 200), (90, 60, 40))]
    raise SystemExit(f"Unknown scenario '{scenario}'. Choose: {', '.join(SCENARIOS)}")


def load_photo_sprites(people, folder):
    """Use real cutout photos (PNG with transparent background) instead of drawn people."""
    files = sorted(glob.glob(os.path.join(folder, "*.png")))
    for p, f in zip(people, files):
        img = cv2.imread(f, cv2.IMREAD_UNCHANGED)
        if img is not None and img.ndim == 3 and img.shape[2] == 4:
            ys, xs = np.nonzero(img[:, :, 3] > 10)
            p.sprite = img[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
            print(f"  person {p.name}: photo {os.path.basename(f)}")
        else:
            print(f"  skipping {f}: needs a transparent background (RGBA PNG)")


# ---------------------------------------------------------------- drawing a person
def draw_person(phase, shirt, pants, skin, hair, H=420):
    """A shaded, human-proportioned figure, RGBA, H pixels tall. phase = walking cycle (radians)."""
    W = int(H * 0.42)
    img = np.zeros((H, W, 4), np.uint8)
    u = H / 8.0                     # 1 head height; adults are ~8 heads tall
    cx = W // 2
    swing = math.sin(phase) * 0.35  # leg/arm swing angle (radians)

    def shade(c, k):
        return tuple(int(min(255, v * k)) for v in c) + (255,)

    def limb(top, length, angle, width, color):
        x0, y0 = top
        x1 = int(x0 + math.sin(angle) * length)
        y1 = int(y0 + math.cos(angle) * length)
        cv2.line(img, (int(x0), int(y0)), (x1, y1), shade(color, 0.8), int(width), cv2.LINE_AA)
        cv2.line(img, (int(x0) - int(width * 0.15), int(y0)), (x1 - int(width * 0.15), y1),
                 shade(color, 1.0), int(width * 0.6), cv2.LINE_AA)
        return x1, y1

    hip_y, sh_y = 4.0 * u, 1.45 * u
    # legs (back leg darker, drawn first)
    for side, k in ((-1, 0.75), (1, 1.0)):
        a = swing * side
        knee = limb((cx + side * 0.28 * u, hip_y), 1.9 * u, a, 0.55 * u, tuple(v * k for v in pants))
        foot = limb(knee, 1.85 * u, a * 0.5, 0.48 * u, tuple(v * k for v in pants))
        cv2.ellipse(img, (foot[0] + int(0.2 * u), foot[1]), (int(0.35 * u), int(0.16 * u)), 0, 0, 360,
                    (30, 30, 30, 255), -1, cv2.LINE_AA)
    # torso
    torso = np.array([[cx - 0.85 * u, sh_y], [cx + 0.85 * u, sh_y],
                      [cx + 0.62 * u, hip_y + 0.2 * u], [cx - 0.62 * u, hip_y + 0.2 * u]], np.int32)
    cv2.fillConvexPoly(img, torso, shade(shirt, 1.0), cv2.LINE_AA)
    cv2.fillConvexPoly(img, np.array([[cx + 0.2 * u, sh_y], [cx + 0.85 * u, sh_y],
                                      [cx + 0.62 * u, hip_y + 0.2 * u], [cx + 0.25 * u, hip_y + 0.2 * u]],
                                     np.int32), shade(shirt, 0.8), cv2.LINE_AA)
    cv2.rectangle(img, (int(cx - 0.62 * u), int(hip_y - 0.1 * u)), (int(cx + 0.62 * u), int(hip_y + 0.35 * u)),
                  shade(pants, 1.0), -1)
    # arms
    for side, k in ((-1, 1.0), (1, 0.85)):
        a = -swing * side * 0.8 + side * 0.08
        elbow = limb((cx + side * 0.78 * u, sh_y + 0.25 * u), 1.35 * u, a, 0.4 * u, tuple(v * k for v in shirt))
        hand = limb(elbow, 1.25 * u, a * 0.7, 0.32 * u, skin)
        cv2.circle(img, hand, int(0.2 * u), shade(skin, 0.95), -1, cv2.LINE_AA)
    # neck + head
    cv2.rectangle(img, (int(cx - 0.2 * u), int(0.85 * u)), (int(cx + 0.2 * u), int(sh_y + 0.1 * u)),
                  shade(skin, 0.85), -1)
    cv2.ellipse(img, (cx, int(0.55 * u)), (int(0.38 * u), int(0.5 * u)), 0, 0, 360, shade(skin, 1.0), -1, cv2.LINE_AA)
    cv2.ellipse(img, (cx, int(0.35 * u)), (int(0.4 * u), int(0.33 * u)), 0, 180, 360, shade(hair, 1.0), -1, cv2.LINE_AA)
    for ex in (-0.14, 0.14):
        cv2.circle(img, (int(cx + ex * u), int(0.55 * u)), max(1, int(0.05 * u)), (40, 30, 30, 255), -1, cv2.LINE_AA)
    return img


def blend(dst, rgba, x, y):
    """Alpha-blend an RGBA image onto dst with its top-left at (x, y); clips at the edges."""
    h, w = rgba.shape[:2]
    H, W = dst.shape[:2]
    x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, W), min(y + h, H)
    if x0 >= x1 or y0 >= y1:
        return
    src = rgba[y0 - y:y1 - y, x0 - x:x1 - x]
    a = src[:, :, 3:4].astype(np.float32) / 255.0
    roi = dst[y0:y1, x0:x1]
    roi[:] = (src[:, :, :3] * a + roi * (1 - a)).astype(np.uint8)


# ---------------------------------------------------------------- the camera
class Renderer:
    """Pinhole camera fixed to the drone, looking forward, tilted down by `tilt_deg`."""

    def __init__(self, width=640, height=480, hfov_deg=54.0, tilt_deg=5.0, seed=1):
        self.W, self.H = width, height
        self.f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
        self.tilt = math.radians(tilt_deg)
        rng = np.random.default_rng(seed)
        # scenery: trees/posts on rings so turning is visible
        self.scenery = []
        for ring, n in ((30.0, 36), (55.0, 48)):
            for i in range(n):
                b = 2 * math.pi * i / n + rng.uniform(-0.05, 0.05)
                kind = rng.integers(0, 3)
                self.scenery.append((ring * math.cos(b), ring * math.sin(b), int(kind)))
        self.noise = rng.integers(-12, 12, (height, width, 1), dtype=np.int16)
        self._sprite_cache = {}

    def project(self, n, e, d, cam):
        """World NED point -> pixel (x, y) and forward distance, or None if behind the camera."""
        cn, ce, cd, yaw = cam
        dn, de, dd = n - cn, e - ce, d - cd
        fwd = dn * math.cos(yaw) + de * math.sin(yaw)
        right = -dn * math.sin(yaw) + de * math.cos(yaw)
        down = dd
        fwd_c = fwd * math.cos(self.tilt) + down * math.sin(self.tilt)
        down_c = -fwd * math.sin(self.tilt) + down * math.cos(self.tilt)
        if fwd_c < 0.3:
            return None
        return self.W / 2 + self.f * right / fwd_c, self.H / 2 + self.f * down_c / fwd_c, fwd_c

    def bearing_offset(self, n, e, cam):
        """Bearing of a point relative to where the camera points, degrees (+ = right)."""
        cn, ce, _, yaw = cam
        b = math.atan2(e - ce, n - cn) - yaw
        return math.degrees(math.atan2(math.sin(b), math.cos(b)))

    def render(self, cam, people, t):
        W, H = self.W, self.H
        frame = np.empty((H, W, 3), np.uint8)
        horizon = int(H / 2 - self.f * math.tan(self.tilt))
        horizon = max(0, min(H, horizon))
        sky = np.linspace(255, 200, max(horizon, 1))[:, None]
        frame[:horizon] = np.stack([sky * 0 + 235, sky * 0.85, sky * 0.62], -1)[:horizon].astype(np.uint8)[:, :1]
        ground = np.linspace(95, 140, H - horizon)[:, None]
        frame[horizon:] = np.stack([ground * 0.55, ground, ground * 0.6], -1).astype(np.uint8)[:, :1]

        items = []
        for (sn, se, kind) in self.scenery:
            items.append(("tree", sn, se, kind))
        for p in people:
            pn, pe = p.position(t)
            items.append(("person", pn, pe, p))
        cn, ce, _, _ = cam
        items.sort(key=lambda it: -math.hypot(it[1] - cn, it[2] - ce))   # far first

        for kind, n, e, obj in items:
            foot = self.project(n, e, 0.0, cam)
            if foot is None:
                continue
            x, y_foot, dist = foot
            if kind == "tree":
                height = (3.5, 6.0, 1.2)[obj]
                top = self.project(n, e, -height, cam)
                if top is None:
                    continue
                h_px = y_foot - top[1]
                w_px = max(2, int(h_px * (0.12, 0.35, 0.3)[obj]))
                if x + w_px < 0 or x - w_px > W:
                    continue
                if obj == 0:      # post
                    cv2.rectangle(frame, (int(x - w_px / 2), int(top[1])), (int(x + w_px / 2), int(y_foot)),
                                  (60, 80, 110), -1)
                elif obj == 1:    # tree
                    cv2.rectangle(frame, (int(x - w_px / 6), int(y_foot - h_px * 0.35)), (int(x + w_px / 6), int(y_foot)),
                                  (40, 60, 90), -1)
                    cv2.ellipse(frame, (int(x), int(top[1] + h_px * 0.35)), (w_px, int(h_px * 0.4)), 0, 0, 360,
                                (40, 110, 50), -1, cv2.LINE_AA)
                else:             # cone / bush
                    cv2.ellipse(frame, (int(x), int(y_foot)), (w_px, int(h_px)), 0, 180, 360, (30, 90, 40), -1, cv2.LINE_AA)
                continue

            p = obj
            head = self.project(n, e, -PERSON_HEIGHT, cam)
            if head is None:
                continue
            h_px = int(y_foot - head[1])
            if h_px < 6 or x < -h_px or x > W + h_px:
                continue
            if p.sprite is not None:
                src = p.sprite
            else:
                phase = round((t * 2 * math.pi * 0.9) / 0.5) * 0.5 if p.speed(t) > 0.1 else 0.0
                key = (id(p), phase)
                if key not in self._sprite_cache:
                    self._sprite_cache[key] = draw_person(phase, p.shirt, p.pants, p.skin, p.hair)
                src = self._sprite_cache[key]
            w_px = max(2, int(src.shape[1] * h_px / src.shape[0]))
            spr = cv2.resize(src, (w_px, h_px), interpolation=cv2.INTER_AREA if h_px < src.shape[0] else cv2.INTER_LINEAR)
            # soft shadow
            cv2.ellipse(frame, (int(x), int(y_foot)), (int(w_px * 0.5), max(1, int(h_px * 0.03))), 0, 0, 360,
                        (50, 75, 45), -1, cv2.LINE_AA)
            blend(frame, spr, int(x - w_px / 2), int(y_foot - h_px))

        # a little sensor noise + blur so it is not perfectly clean
        frame = np.clip(frame.astype(np.int16) + self.noise, 0, 255).astype(np.uint8)
        return cv2.GaussianBlur(frame, (3, 3), 0)

    def ground_truth(self, cam, people, t):
        """For each person: bearing offset (deg), distance (m), and whether they are in view."""
        half = math.degrees(math.atan((self.W / 2) / self.f))
        out = []
        for p in people:
            n, e = p.position(t)
            off = self.bearing_offset(n, e, cam)
            dist = math.hypot(n - cam[0], e - cam[1])
            out.append({"name": p.name, "n": n, "e": e, "offset_deg": off, "dist": dist,
                        "visible": abs(off) < half})
        return out
