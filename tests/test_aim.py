#!/usr/bin/env python3
"""Tests for the turret aiming math and fire rule. Runs anywhere (no Pi needed):
    python3 -m unittest tests/test_aim.py -v
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

import aim  # noqa: E402


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class TestAim(unittest.TestCase):
    def test_offset(self):
        self.assertAlmostEqual(aim.offset(320, 640), 0.0)
        self.assertAlmostEqual(aim.offset(0, 640), -1.0)
        self.assertAlmostEqual(aim.offset(640, 640), 1.0)
        self.assertAlmostEqual(aim.offset(336, 640, aim_x=0.05), 0.0)

    def test_yaw(self):
        self.assertEqual(aim.yaw_rate_deg(0.04), 0.0)            # inside deadband
        self.assertAlmostEqual(aim.yaw_rate_deg(0.5), 20.0)       # 40 * 0.5
        self.assertEqual(aim.yaw_rate_deg(1.0), 30.0)             # capped
        self.assertEqual(aim.yaw_rate_deg(-1.0), -30.0)           # turns left


class TestPickTarget(unittest.TestCase):
    A = (100, 100, 50, 100)      # area 5000
    B = (400, 100, 52, 105)      # area 5460: a bit bigger than A
    C = (400, 50, 100, 200)      # area 20000: clearly nearer

    def test_empty(self):
        self.assertIsNone(aim.pick_target([], self.A))

    def test_first_pick_is_biggest(self):
        self.assertEqual(aim.pick_target([self.A, self.B]), self.B)

    def test_sticks_when_other_only_slightly_bigger(self):
        moved = (105, 100, 50, 100)              # A moved a little
        self.assertEqual(aim.pick_target([moved, self.B], self.A), moved)

    def test_switches_when_other_clearly_nearer(self):
        self.assertEqual(aim.pick_target([self.A, self.C], self.A), self.C)

    def test_takes_nearest_when_old_target_gone(self):
        self.assertEqual(aim.pick_target([self.B], self.A), self.B)


class TestFollow(unittest.TestCase):
    def test_range_from_box(self):
        f = aim.focal_px(640, 54.0)                       # ~628 px
        self.assertAlmostEqual(aim.estimate_range(f * 1.7 / 4.0, f), 4.0)
        self.assertGreater(aim.estimate_range(50, f), aim.estimate_range(100, f))

    def test_bearing(self):
        f = aim.focal_px(640, 54.0)
        self.assertAlmostEqual(aim.bearing_rad(320, 640, f), 0.0)
        self.assertAlmostEqual(math.degrees(aim.bearing_rad(640, 640, f)), 27.0)
        self.assertLess(aim.bearing_rad(100, 640, f), 0.0)

    def test_box_cut_off(self):
        self.assertTrue(aim.box_cut_off(100, 375, 480))     # feet 5 px from the bottom edge
        self.assertTrue(aim.box_cut_off(3, 200, 480))       # head at the top
        self.assertFalse(aim.box_cut_off(100, 200, 480))

    def test_cut_off_range(self):
        f = aim.focal_px(640, 54.0)
        r = aim.cut_off_range(2.0, 5.0, 480, f)
        self.assertAlmostEqual(r, 4.36, delta=0.05)          # 2 m up, 5 deg tilt: feet leave at ~4.4 m
        self.assertGreater(aim.cut_off_range(3.0, 5.0, 480, f), r)
        self.assertIsNone(aim.cut_off_range(None, 5.0, 480, f))

    def test_holds_near_wanted_distance(self):
        self.assertEqual(aim.follow_speed(4.25, 0.0, want_m=4.0), 0.0)
        self.assertEqual(aim.follow_speed(3.75, 0.0, want_m=4.0), 0.0)

    def test_approaches_and_backs_off(self):
        self.assertGreater(aim.follow_speed(8.0, 0.0), 0.0)
        self.assertLess(aim.follow_speed(2.0, 0.0), 0.0)

    def test_speed_limits(self):
        self.assertEqual(aim.follow_speed(50.0, 0.0, max_fwd=1.5), 1.5)
        self.assertEqual(aim.follow_speed(0.5, 0.0, max_back=1.2), -1.2)

    def test_turns_before_moving(self):
        centred = aim.follow_speed(8.0, 0.0)
        self.assertLess(aim.follow_speed(8.0, 0.3), centred)
        self.assertEqual(aim.follow_speed(8.0, 0.6), 0.0)  # person off to the side: turn only

    def test_clipped_box_backs_off(self):
        self.assertEqual(aim.follow_speed(8.0, 0.0, clipped=True, max_back=1.2), -1.2)   # closer than it looks
        self.assertEqual(aim.follow_speed(2.0, 0.0, clipped=True, max_back=1.2), -1.2)

    def test_matches_walking_speed(self):
        self.assertAlmostEqual(aim.follow_speed(4.0, 0.0, person_speed=1.0), 1.0)    # walking away
        self.assertAlmostEqual(aim.follow_speed(4.0, 0.0, person_speed=-1.0), -1.0)  # walking at us

    def test_leash(self):
        self.assertEqual(aim.leash(1.0, 0.0, 5.0, 0.0, 0.0, 0.0, 20.0), (1.0, 0.0))    # inside
        self.assertEqual(aim.leash(1.0, 0.0, 20.0, 0.0, 0.0, 0.0, 20.0), (0.0, 0.0))   # at edge, going out
        self.assertEqual(aim.leash(-1.0, 0.0, 20.0, 0.0, 0.0, 0.0, 20.0), (-1.0, 0.0)) # coming back in
        vn, ve = aim.leash(1.0, 1.0, 20.0, 0.0, 0.0, 0.0, 20.0)                        # slides along the edge
        self.assertAlmostEqual(vn, 0.0)
        self.assertAlmostEqual(ve, 1.0)


class TestYawTracker(unittest.TestCase):
    def setUp(self):
        self.clk = FakeClock()
        self.yt = aim.YawTracker(clock=self.clk)

    def step(self, err, bearing, heading, dt=0.1):
        self.clk.t += dt
        return self.yt.update(err, bearing, heading)

    def test_no_heading_is_plain_p(self):
        self.assertEqual(self.yt.update(0.5, 13.0, None), aim.yaw_rate_deg(0.5))

    def test_learns_walking_rate(self):
        # person moving around the drone at 10 deg/s, drone not turning, person centred
        out = [self.step(0.0, 0.0 + 1.0 * i, 0.0) for i in range(30)]
        self.assertAlmostEqual(out[-1], 10.0, delta=0.5)

    def test_still_person_no_turn(self):
        out = [self.step(0.0, 0.0, 90.0) for _ in range(20)]
        self.assertEqual(out[-1], 0.0)

    def test_drone_turning_toward_still_person(self):
        # drone turns right 10 deg/s, person drifts left in the image by the same: world bearing fixed
        out = [self.step(0.0, -1.0 * i, 1.0 * i) for i in range(20)]
        self.assertAlmostEqual(out[-1], 0.0, delta=0.01)

    def test_jump_resets(self):
        for i in range(20):
            self.step(0.0, 1.0 * i, 0.0)
        self.assertEqual(self.step(0.0, 60.0, 0.0), 0.0)    # different person: start over

    def test_limit(self):
        out = [self.step(0.0, 10.0 * i, 0.0) for i in range(30)]
        self.assertLessEqual(max(out), 30.0)


class TestFollowController(unittest.TestCase):
    def setUp(self):
        self.clk = FakeClock()
        self.fc = aim.FollowController(want_m=4.5, band_m=1.5, accel=0.7, clock=self.clk)

    def test_starts_early_for_walker(self):
        fc = aim.FollowController(want_m=5.0, band_m=1.0, clock=self.clk)
        self.clk.t += 0.1
        self.assertEqual(fc.update(5.8), 0.0)                               # inside band, still
        self.clk.t += 0.1
        self.assertGreater(fc.update(5.8, person_speed=1.0), 0.0)           # walking off: go now

    def run_for(self, seconds, range_m, **kw):
        out = []
        for _ in range(int(seconds * 10)):
            self.clk.t += 0.1
            out.append(self.fc.update(range_m, **kw))
        return out

    def test_inside_band_only_turns(self):
        self.assertEqual(max(abs(v) for v in self.run_for(3, 5.5)), 0.0)    # 5.5 m: inside 3-6 m

    def test_outside_band_flies_with_ramp(self):
        out = self.run_for(3, 8.0)
        self.assertGreater(out[-1], 1.0)
        steps = [b - a for a, b in zip(out, out[1:])]
        self.assertLessEqual(max(steps), 0.07 + 1e-9)                       # 0.7 m/s^2 at 10 Hz

    def test_stops_back_near_follow_dist(self):
        self.run_for(3, 8.0)
        out = self.run_for(6, 4.5)
        self.assertEqual(out[-1], 0.0)
        self.assertFalse(self.fc.moving)

    def test_cut_off_backs_away(self):
        out = self.run_for(3, 5.0, clipped=True)
        self.assertAlmostEqual(out[-1], -0.5, delta=0.05)                    # eases back
        out = self.run_for(3, 5.0, clipped=True, person_speed=-1.0)
        self.assertLess(out[-1], -1.1)                                       # faster if they walk at us

    def test_lost_slows_to_stop(self):
        self.run_for(3, 8.0)
        out = self.run_for(2, None)
        self.assertEqual(out[-1], 0.0)


class TestFireRule(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.rule = aim.FireRule(tolerance=0.05, frames=3, cooldown=1.5, max_bursts=2, clock=self.clock)

    def feed(self, n, err=0.0, h=0.5, allowed=True):
        return [self.rule.update(err, h, allowed) for _ in range(n)]

    def test_needs_frames_in_a_row(self):
        self.assertEqual(self.feed(3), [False, False, True])

    def test_streak_resets_when_lost(self):
        self.feed(2)
        self.rule.update(None, 0, True)          # target lost
        self.assertEqual(self.feed(3), [False, False, True])

    def test_off_centre_never_fires(self):
        self.assertFalse(any(self.feed(10, err=0.2)))

    def test_not_allowed_never_fires(self):
        self.assertFalse(any(self.feed(10, allowed=False)))

    def test_cooldown_and_limit(self):
        self.assertTrue(self.feed(3)[-1])
        self.assertFalse(any(self.feed(5)))      # still in cooldown
        self.clock.t += 2
        self.assertTrue(any(self.feed(3)))       # second burst
        self.clock.t += 10
        self.assertFalse(any(self.feed(10)))     # limit of 2 reached
        self.assertIn("EMPTY", self.rule.status())

    def test_min_height(self):
        rule = aim.FireRule(frames=1, min_height=0.3, clock=self.clock)
        self.assertFalse(rule.update(0.0, 0.2, True))   # too far away
        self.assertTrue(rule.update(0.0, 0.4, True))


if __name__ == "__main__":
    unittest.main()
