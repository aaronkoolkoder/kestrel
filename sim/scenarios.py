"""Simulated people for sim/run_sim.py. Each scenario gives the person's face position over time
in the drone's START frame: x = metres forward of where the drone pointed when Offboard began,
y = metres to the right. t = seconds since Offboard began.
"""
import math

FACE_HEIGHT = 1.6       # m above the ground


def _circle(r, speed, start_deg=0.0):
    w = speed / r
    a0 = math.radians(start_deg)
    return lambda t: (r * math.cos(a0 + w * t), r * math.sin(a0 + w * t))


def _across(dist, half, speed):
    """Walk left-right-left along a line `dist` m ahead, between y = -half and +half."""
    period = 4 * half / speed
    def f(t):
        p = (t / period + 0.25) % 1.0          # start in the middle, walking right
        y = -half + 4 * half * p if p < 0.5 else 3 * half - 4 * half * p
        return dist, y
    return f


def _path(points, speed):
    """Walk along waypoints at `speed`, then stand still at the last one."""
    segs = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        segs.append(((x0, y0), (x1, y1), math.hypot(x1 - x0, y1 - y0)))
    def f(t):
        d = speed * t
        for (x0, y0), (x1, y1), L in segs:
            if d <= L:
                k = d / L
                return x0 + (x1 - x0) * k, y0 + (y1 - y0) * k
            d -= L
        return points[-1]
    return f


# name: (script, person(t), seconds, altitude m, description)
SCENARIOS = {
    # ---- turret.py: holds its spot, only turns ----
    "turret_side_step": ("turret", lambda t: (4.0, -0.8) if t < 4 else (4.0, 0.8) if t < 10 else (4.0, -0.8), 16, 1.8,
                         "person 4 m away jumps 23 deg left/right (step response)"),
    "turret_walk_across": ("turret", _across(4.0, 2.5, 1.4), 20, 1.8,
                           "walks left-right 4 m in front at 1.4 m/s (up to 20 deg/s)"),
    "turret_circle_walk": ("turret", _circle(4.0, 1.4), 20, 1.8,
                           "walks a circle round the drone, r 4 m, 1.4 m/s (20 deg/s steady)"),
    "turret_circle_jog": ("turret", _circle(4.0, 2.8), 20, 1.8,
                          "jogs a circle, r 4 m, 2.8 m/s (40 deg/s steady)"),
    "turret_circle_run": ("turret", _circle(4.0, 4.5), 16, 1.8,
                          "runs a circle, r 4 m, 4.5 m/s (64 deg/s: faster than 45 deg/s)"),
    "turret_walk_away": ("turret", _path([(3.0, 0.4), (14.0, 1.5)], 0.6), 22, 1.8,
                         "starts 3 m away, slowly walks away to 14 m (range test)"),
    "turret_close_step": ("turret", lambda t: (2.0, -0.4) if t < 4 else (2.0, 0.4) if t < 10 else (2.0, -0.4), 16, 1.8,
                          "person 2 m away jumps 23 deg left/right (near enough for the wide lens to spot)"),
    "turret_close_walk_away": ("turret", _path([(2.0, 0.2), (9.0, 0.9)], 0.5), 18, 1.8,
                               "starts 2 m away, slowly walks away to 9 m (range test, wide lens)"),
    # ---- face_follow.py: turns and flies forward/back ----
    "follow_walk_away": ("follow", _path([(2.0, 0.0), (14.0, 0.0)], 1.0), 22, 1.8,
                         "starts 2 m ahead, walks straight away at 1.0 m/s for 12 m, stops"),
    "follow_turn_corner": ("follow", _path([(2.0, 0.0), (8.0, 0.0), (8.0, 8.0)], 0.9), 26, 1.8,
                           "walks away 6 m, turns 90 deg right, walks 8 m, stops (0.9 m/s)"),
    "follow_brisk_walk": ("follow", _path([(2.0, 0.0), (20.0, 0.0)], 1.4), 18, 1.8,
                          "walks away at 1.4 m/s (faster than the 1 m/s forward limit)"),
    "follow_jog_away": ("follow", _path([(2.0, 0.0), (24.0, 0.0)], 2.0), 16, 1.8,
                        "jogs away at 2 m/s (faster than the 1.5 m/s limit), stops after 11 s (range test)"),
    # ---- pilot's sticks while tracking: used by sim/stick_test.py ----
    "turret_sticks": ("turret", lambda t: (2.5, 0.3), 60, 2.0, "person stands still 2.5 m away"),
    "follow_sticks": ("follow", lambda t: (2.5, 0.3), 60, 2.0, "person stands still 2.5 m away"),
    "follow_height": ("follow", lambda t: (2.5 + 0.45 * min(10.0, max(0.0, t - 14)), 0.2,
                                           1.0 if 26 < t < 35 else FACE_HEIGHT), 70, 2.0,
                      "stands 14 s, walks 4.5 m away, crouches (face 1.0 m up) for 9 s, stands up"),
    # ---- camera stall in the middle of a run ----
    "turret_camera_stall": ("turret", lambda t: (4.0, 1.0), 14, 1.8,
                            "camera stops at t=5 s (as it did on the drone); what does PX4 do?"),
    "follow_camera_stall": ("follow", _path([(2.0, 0.0), (14.0, 0.0)], 1.0), 14, 1.8,
                            "camera stops at t=5 s while following forward at ~1 m/s"),
}
STALL_AT = {"turret_camera_stall": 5.0, "follow_camera_stall": 5.0}
