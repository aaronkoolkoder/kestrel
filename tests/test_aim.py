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
