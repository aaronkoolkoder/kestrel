#!/usr/bin/env python3
"""Tests for the turret aiming math and fire rule. Runs anywhere (no Pi needed):
    python3 -m unittest tests/test_aim.py -v
"""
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


class TestFireRule(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.rule = aim.FireRule(tolerance=0.05, frames=3, max_on=10, rest=1.5, max_total=15, clock=self.clock)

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

    def run_for(self, seconds, err=0.0, allowed=True):
        out = []
        for _ in range(round(seconds * 10)):
            self.clock.t += 0.1
            out.append(self.rule.update(err, 0.5, allowed))
        return out

    def test_sprays_without_a_break(self):
        self.feed(3)
        self.assertTrue(all(self.run_for(5)))
        self.assertAlmostEqual(self.rule.total, 5.0)

    def test_short_miss_keeps_spraying_long_one_stops(self):
        self.feed(3)
        self.run_for(1)
        self.assertTrue(all(self.run_for(0.2, err=None)))
        self.assertTrue(all(self.run_for(1)))
        self.assertFalse(self.run_for(0.5, err=None)[-1])
        self.assertEqual(self.feed(3), [False, False, True])     # has to lock on again

    def test_stops_at_once_when_not_allowed(self):
        self.feed(3)
        self.run_for(1)
        self.assertFalse(self.run_for(0.1, allowed=False)[0])

    def test_rest_and_limit(self):
        self.feed(3)
        out = self.run_for(11)
        self.assertTrue(all(out[:99]))
        self.assertFalse(any(out[101:]))         # resting after 10 s
        self.run_for(20)
        self.assertLess(self.rule.total, 15.2)   # limit of 15 s reached
        self.assertFalse(self.rule.on)
        self.assertIn("EMPTY", self.rule.status())

    def test_min_height(self):
        rule = aim.FireRule(frames=1, min_height=0.3, clock=self.clock)
        self.assertFalse(rule.update(0.0, 0.2, True))   # too far away
        self.assertTrue(rule.update(0.0, 0.4, True))

    def test_out_of_range_never_fires(self):
        # Too far (--max-range): no burst, and the lock streak starts again once in range.
        self.assertFalse(any(self.rule.update(0.0, 0.5, True, in_range=False) for _ in range(10)))
        self.assertEqual([self.rule.update(0.0, 0.5, True, in_range=True) for _ in range(3)],
                         [False, False, True])


class TestGeometry(unittest.TestCase):
    def test_bearing(self):
        self.assertAlmostEqual(aim.bearing_deg(0.0), 0.0)
        self.assertAlmostEqual(aim.bearing_deg(1.0, 53.5), 26.75)  # image edge = half the view
        self.assertAlmostEqual(aim.bearing_deg(-1.0, 53.5), -26.75)

    def test_face_distance(self):
        self.assertAlmostEqual(aim.face_distance(0.12, 53.5), 1.32, places=2)
        self.assertAlmostEqual(aim.face_distance(0.03, 53.5), 5.29, places=2)


class TestFaceFrac(unittest.TestCase):
    def test_undoes_face_distance(self):
        for d in (0.5, 2.0, 5.0):
            self.assertAlmostEqual(aim.face_distance(aim.face_frac(d)), d)
        self.assertAlmostEqual(aim.face_frac(0.5, 90.0), 0.16)


class TestHeadingTracker(unittest.TestCase):
    def tracker(self, **kw):
        return aim.HeadingTracker(gain=2.0, max_rate=45.0, deadband=0.5, search=1.5, **kw)

    def test_turns_toward_target(self):
        tr = self.tracker()
        self.assertAlmostEqual(tr.update(10.0, 0.0, 0.0, 0.0, 0.1), 20.0)      # 2 deg/s per deg
        self.assertEqual(tr.update(-40.0, 0.0, 0.0, 0.2, 0.3), -45.0)           # capped (new target: no rate yet)

    def test_no_overshoot_from_camera_delay(self):
        # Frame taken when the drone pointed at 0 deg showed the target 10 deg right.
        # By the time the detection is ready the drone has turned to 10 deg: stop turning.
        tr = self.tracker()
        self.assertEqual(tr.update(10.0, 0.0, 10.0, 0.0, 0.1), 0.0)

    def test_deadband(self):
        tr = self.tracker()
        self.assertEqual(tr.update(0.3, 0.0, 0.0, 0.0, 0.1), 0.0)

    def test_matches_a_moving_target(self):
        # Target walks round the drone at 20 deg/s; the drone keeps pointing at it.
        tr = self.tracker()
        for i in range(30):
            t = i / 15
            out = tr.update(0.0, 20.0 * t, 20.0 * t + 2.0, t, t + 0.1)
        self.assertAlmostEqual(out, 20.0, delta=1.0)       # turns at the target's speed, no lag needed

    def test_jump_is_not_movement(self):
        # Target jumps 23 deg in one frame (someone else, or a bad detection): aim at it,
        # but don't think it's moving at 345 deg/s and keep swinging past it.
        tr = self.tracker()
        for i in range(10):
            tr.update(0.0, 0.0, 0.0, i / 15, i / 15 + 0.1)
        tr.update(23.0, 0.0, 0.0, 10 / 15, 10 / 15 + 0.1)
        self.assertEqual(tr.rate, 0.0)
        self.assertEqual(tr.update(0.0, 23.0, 23.0, 11 / 15, 11 / 15 + 0.1), 0.0)   # there: stop

    def test_search_then_stop(self):
        tr = self.tracker()
        for i in range(15):
            t = i / 15
            tr.update(0.0, 30.0 * t, 30.0 * t, t, t + 0.1)
        t_last = 14 / 15
        self.assertGreater(tr.update(None, 0.0, 30.0 * (t_last + 0.5), t_last + 0.5, t_last + 0.5), 20.0)
        self.assertEqual(tr.update(None, 0.0, 60.0, t_last + 2.0, t_last + 2.0), 0.0)   # gave up
        self.assertEqual(tr.update(None, 0.0, 60.0, t_last + 2.1, t_last + 2.1), 0.0)


if __name__ == "__main__":
    unittest.main()
