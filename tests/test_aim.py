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


class TestFireRule(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.rule = aim.FireRule(tolerance=0.05, frames=3, max_on=10, rest=1.5, max_total=15, clock=self.clock)

    def feed(self, n, err=0.0, h=0.5, allowed=True):
        return [self.rule.update(err, h, allowed) for _ in range(n)]

    def test_needs_frames_in_a_row(self):
        self.assertEqual(self.feed(3), [False, False, True])

    def test_two_missed_frames_are_forgiven(self):
        self.feed(2)
        self.assertEqual(self.feed(2, err=None), [False, False])     # no target: waits, doesn't fire
        self.assertEqual(self.feed(1), [True])

    def test_streak_resets_when_lost_for_longer(self):
        self.feed(2)
        self.feed(3, err=None)
        self.assertEqual(self.feed(3), [False, False, True])

    def test_off_centre_frame_resets_streak(self):
        self.feed(2)
        self.feed(1, err=0.2)
        self.assertEqual(self.feed(3), [False, False, True])

    def test_never_starts_on_a_missed_frame(self):
        self.feed(5, allowed=False)              # locked, but the pilot is flying
        self.assertFalse(self.feed(1, err=None)[0])
        self.assertTrue(self.feed(1)[0])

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


class TestFaceHeight(unittest.TestCase):
    def test_level_and_tilted(self):
        self.assertAlmostEqual(aim.face_height(2.5, 0, 0), 0.0)
        self.assertAlmostEqual(aim.face_height(2.5, 0, 0, tilt=11), -2.5 * math.tan(math.radians(11)))
        self.assertAlmostEqual(aim.face_height(2.5, 0, 0, tilt=11, pitch=11), 0.0)    # nose up cancels it
        self.assertGreater(aim.face_height(2.5, 0, -0.3), 0.4)                         # high in the image

    def test_undoes_the_camera(self):
        # A face 3 m ahead, 0.4 m right, 0.6 m below; drone rolled 6 and pitched -8 deg, camera 11 down.
        r, p, t = (math.radians(x) for x in (6, -8, 11))
        n, e, d = 3.0, 0.4, 0.6
        x, z1 = n * math.cos(p) - d * math.sin(p), n * math.sin(p) + d * math.cos(p)
        y, z = e * math.cos(r) + z1 * math.sin(r), -e * math.sin(r) + z1 * math.cos(r)
        lens, down = x * math.cos(t) + z * math.sin(t), -x * math.sin(t) + z * math.cos(t)
        up = aim.face_height(math.hypot(n, e), y / lens, down / lens / 0.75, 11, 6, -8)
        self.assertAlmostEqual(up, -0.6, places=6)


class TestHeightKeeper(unittest.TestCase):
    def fly(self, k, seconds, height, pilot=0.0, face=None, sink=0.0, t0=[0.0]):
        """Simple drone: does what it's told, plus a steady sink. face: height of the face or None."""
        for _ in range(round(seconds * 15)):
            t0[0] += 1 / 15
            down = k.update(height, 0.0, pilot, None if face is None else face - height, t0[0])
            height -= (down + sink) / 15
        return height

    def test_holds_against_sinking(self):
        self.assertAlmostEqual(self.fly(aim.HeightKeeper(), 30, 2.0, sink=0.05), 2.0, delta=0.08)

    def test_throttle_sets_a_new_height(self):
        k = aim.HeightKeeper()
        h = self.fly(k, 2, self.fly(k, 2, 2.0), pilot=-0.5)
        self.assertAlmostEqual(h, 3.0, delta=0.05)
        self.assertAlmostEqual(self.fly(k, 10, h), h, delta=0.05)

    def test_hold_ignores_the_face(self):
        self.assertAlmostEqual(self.fly(aim.HeightKeeper(), 10, 2.5, face=1.0), 2.5, delta=0.01)

    def test_face_mode(self):
        k = aim.HeightKeeper(face=True)
        h = self.fly(k, 1, 2.6, face=1.6)
        self.assertGreater(h, 2.25)                                  # slowly
        h = self.fly(k, 10, h, face=1.6)
        self.assertAlmostEqual(h, 2.1, delta=0.15)
        self.assertAlmostEqual(self.fly(k, 10, h), h, delta=0.05)    # face lost: stays
        self.assertAlmostEqual(self.fly(k, 10, h, face=0.4), 1.5, delta=0.15)     # lower limit
        self.assertAlmostEqual(self.fly(k, 20, h, face=4.0), 3.0, delta=0.15)     # upper limit

    def test_face_mode_keeps_the_pilots_offset(self):
        k = aim.HeightKeeper(face=True)
        h = self.fly(k, 10, 2.1, face=1.6)
        h = self.fly(k, 3, h, pilot=-0.5, face=1.6)
        self.assertAlmostEqual(self.fly(k, 10, h, face=1.6), h, delta=0.15)       # 3.6 m, above the limit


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



class TestDistanceKeeper(unittest.TestCase):
    def test_p_only_is_the_old_rule(self):
        k = aim.DistanceKeeper(fwd_gain=1.0, fwd_i=0.0, max_fwd=1.0, max_back=0.3, deadband=0.15)
        self.assertAlmostEqual(k.update(0.6, True, 0.1), 0.6)
        self.assertEqual(k.update(0.1, True, 0.1), 0.0)            # within the deadband
        self.assertAlmostEqual(k.update(2.0, True, 0.1), 1.0)      # capped forward
        self.assertAlmostEqual(k.update(-1.0, True, 0.1), -0.3)    # capped back
        self.assertEqual(k.update(1.0, False, 0.1), 0.0)           # not facing them: no move

    def test_i_catches_up_with_a_walker(self):
        # Person walks away at 1 m/s. P alone settles 1 m too far; with I the gap closes.
        def trail(fwd_i):
            k, gap = aim.DistanceKeeper(fwd_gain=1.0, fwd_i=fwd_i, max_fwd=1.5, deadband=0.15), 0.0
            for _ in range(300):                                   # 20 s at 15 fps
                gap += (1.0 - k.update(gap, True, 1 / 15)) / 15
            return gap
        self.assertAlmostEqual(trail(0.0), 1.0, delta=0.05)
        self.assertLess(trail(0.8), 0.2)

    def test_i_never_pushes_toward_someone_who_stopped(self):
        k = aim.DistanceKeeper(fwd_gain=1.0, fwd_i=1.0, max_fwd=1.5, deadband=0.15)
        for _ in range(60):
            k.update(0.8, True, 0.1)                               # built up while they walked
        self.assertGreater(k.integral, 0)
        self.assertLessEqual(k.update(-0.05, True, 0.1), 0.0)      # now closer than the distance
        self.assertEqual(k.integral, 0.0)

    def test_cleared_when_not_facing_or_lost(self):
        k = aim.DistanceKeeper(fwd_gain=1.0, fwd_i=1.0)
        for _ in range(20):
            k.update(0.8, True, 0.1)
        k.update(0.8, False, 0.1)
        self.assertEqual(k.integral, 0.0)
        for _ in range(20):
            k.update(0.8, True, 0.1)
        self.assertEqual(k.update(None, True, 0.1), 0.0)
        self.assertEqual(k.integral, 0.0)

    def test_i_capped_and_holds_inside_deadband(self):
        k = aim.DistanceKeeper(fwd_gain=1.0, fwd_i=1.0, max_fwd=1.2, deadband=0.15)
        for _ in range(500):
            k.update(3.0, True, 0.1)
        self.assertLessEqual(k.fwd_i * k.integral, 1.2 + 1e-9)    # I alone never above max_fwd
        k.reset()
        for _ in range(10):
            k.update(0.5, True, 0.1)
        held = k.integral
        v = k.update(0.1, True, 0.1)                                # inside the deadband: keeps pace
        self.assertEqual(k.integral, held)
        self.assertAlmostEqual(v, held)

    def test_d_brakes_while_the_gap_closes(self):
        k = aim.DistanceKeeper(fwd_gain=2.0, fwd_d=0.5, max_fwd=1.5, max_back=0.3, deadband=0.15)
        p_only = aim.DistanceKeeper(fwd_gain=2.0, max_fwd=1.5, max_back=0.3, deadband=0.15)
        for i in range(15):                                        # closing at 1 m/s from 0.8 m too far
            gap = 0.8 - i / 15
            v, v0 = k.update(gap, True, 1 / 15), p_only.update(gap, True, 1 / 15)
        self.assertLess(v, v0 - 0.2)
        self.assertLess(k.rate, -0.5)

    def test_d_does_nothing_at_a_steady_gap_and_resets(self):
        k = aim.DistanceKeeper(fwd_gain=2.0, fwd_d=0.5)
        for _ in range(30):
            v = k.update(0.5, True, 1 / 15)
        self.assertAlmostEqual(v, 1.0)
        self.assertEqual(k.update(None, True, 0.1), 0.0)
        self.assertEqual((k.rate, k.prev), (0.0, None))

    def test_slower_near_them_so_it_can_stop(self):
        k = aim.DistanceKeeper(fwd_gain=2.0, fwd_i=1.0, fwd_d=1.0, max_fwd=1.5)
        k.integral, k.rate, k.prev = 1.5, 1.0, 0.05              # wound up and catching up
        self.assertAlmostEqual(k.update(0.05, True, 1 / 15), 0.75 / 0.7, places=2)   # not 1.5
        k.integral, k.rate, k.prev = 0.0, 2.0, -0.69 - 2.0 / 15  # D alone would ask for 0.6 m/s
        self.assertLess(k.update(-0.69, True, 1 / 15), 0.02)      # stopping room used up
        k.integral, k.rate, k.prev = 1.5, 0.0, 0.5
        self.assertAlmostEqual(k.update(0.5, True, 1 / 15), 1.5)  # further back: full speed

    def test_long_gap_counts_as_at_most_0_2_s(self):
        k = aim.DistanceKeeper(fwd_gain=1.0, fwd_i=1.0)
        k.update(1.0, True, 5.0)
        self.assertAlmostEqual(k.integral, 0.2)


if __name__ == "__main__":
    unittest.main()
