#!/usr/bin/env python3
"""Tests for flight/vehicle.py's keep-alive and heading history, without a Pixhawk:
    python3 -m unittest tests/test_vehicle.py -v
"""
import os
import sys
import threading
import time
import types
import unittest
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "flight"))

import vehicle  # noqa: E402


class FakeMav:
    def __init__(self):
        self.sent, self.commands = [], []

    def command_long_send(self, *args):
        self.commands.append(args)

    def set_position_target_local_ned_send(self, *args):
        self.sent.append((time.time(), args))


def make_vehicle():
    v = object.__new__(vehicle.Vehicle)       # skip __init__: no serial port
    v.m = types.SimpleNamespace(mav=FakeMav(), target_system=1, target_component=1)
    v.mavutil = types.SimpleNamespace(mavlink=types.SimpleNamespace(MAV_FRAME_BODY_NED=8, MAV_FRAME_LOCAL_NED=1,
                                                                MAV_CMD_DO_SET_MODE=176))
    v._send_lock = threading.Lock()
    v._last_sp, v._last_sp_time = None, 0.0
    v._headings = deque(maxlen=200)
    v.px4, v.mode, v.follow_mode = True, "POSCTL", "OFFBOARD"
    v.position, v.swc, v._rc_time = None, None, 0.0
    v._init_sticks()
    threading.Thread(target=v._keepalive, daemon=True).start()
    return v


class TestKeepAlive(unittest.TestCase):
    def test_silent_before_first_setpoint(self):
        v = make_vehicle()
        time.sleep(0.5)
        self.assertEqual(v.m.mav.sent, [])

    def test_quiet_while_script_streams(self):
        v = make_vehicle()
        for _ in range(10):
            v.send_velocity(0.5, 0, 0, 0.3)
            time.sleep(0.07)
        speeds = [args[8] for _, args in v.m.mav.sent]
        self.assertEqual(speeds, [0.5] * 10)       # nothing extra slipped in

    def test_hover_when_script_stalls(self):
        v = make_vehicle()
        v.send_velocity(1.0, 0, 0, 0.5)
        t0 = time.time()
        time.sleep(1.0)
        extra = [(t, args) for t, args in v.m.mav.sent[1:]]
        self.assertGreaterEqual(len(extra), 5)                       # kept streaming (~10 Hz)
        self.assertLess(extra[0][0] - t0, 0.45)                      # within ~0.3 s
        for _, args in extra:
            self.assertEqual(args[8:11], (0.0, 0.0, 0.0))            # zero velocity
            self.assertEqual(args[-1], 0.0)                          # no turning

    def test_hold_repeats_position(self):
        v = make_vehicle()
        v.send_hold_and_yaw(3.0, -2.0, -1.8, 0.7)
        time.sleep(0.6)
        last = v.m.mav.sent[-1][1]
        self.assertEqual(last[5:8], (3.0, -2.0, -1.8))
        self.assertEqual(last[-1], 0.0)


class TestSticks(unittest.TestCase):
    def setUp(self):
        self.v = make_vehicle()
        self.v.mode, self.v.swc, self.v.position = "OFFBOARD", 1500, (0.0, 0.0, -2.0)

    def push(self, seconds=0.0, roll=0.0, pitch=0.0, throttle=0.0, yaw=0.0):
        end = time.time() + seconds
        while True:
            self.v._rc_time = time.time()
            self.v._sticks(roll, pitch, throttle, yaw)
            if time.time() >= end:
                return
            time.sleep(0.05)

    def test_throttle_waits_for_the_middle(self):
        self.push(throttle=0.6)                    # still up from climbing when SwC is flipped
        self.assertEqual(self.v.climb_rate(), 0.0)
        self.push(throttle=0.05)
        self.push(throttle=0.6)
        self.assertLess(self.v.climb_rate(), -0.4)
        self.push(throttle=-1.0)
        self.assertAlmostEqual(self.v.climb_rate(), self.v.DESCEND)
        self.push(throttle=-0.08)
        self.assertEqual(self.v.climb_rate(), 0.0)

    def test_throttle_never_hands_back_control(self):
        self.push(0.5, throttle=1.0, yaw=0.3)      # the yaw stick gets nudged along with it
        self.push(0.5, throttle=-1.0)
        self.assertEqual(self.v.m.mav.commands, [])

    def test_floor(self):
        self.push()
        self.v._home_z, self.v.position = -0.5, (0.0, 0.0, -1.4)     # 0.9 m above take-off
        self.push(throttle=-1.0)
        self.assertEqual(self.v.climb_rate(), 0.0)
        self.push(throttle=1.0)
        self.assertLess(self.v.climb_rate(), 0.0)  # may still climb

    def test_pilot_flying_at_once(self):
        self.push()
        self.assertFalse(self.v.pilot_flying())
        self.push(0.3, pitch=0.5)
        self.assertTrue(self.v.pilot_flying())     # though the mode still says OFFBOARD
        self.setUp()
        self.v.swc = 1000
        self.assertTrue(self.v.pilot_flying())

    def test_stale_sticks_stop_the_climb_then_the_setpoints(self):
        self.push()
        self.push(throttle=1.0)
        self.v._rc_time = time.time() - 0.6
        self.assertEqual(self.v.climb_rate(), 0.0)
        self.assertFalse(self.v._let_go())
        self.v._rc_time = time.time() - 2
        self.v.send_velocity(0.5, 0, 0, 0)
        self.assertEqual(self.v.m.mav.sent, [])

    def test_tilt_and_turn_hand_back_control(self):
        for stick in ({"roll": -0.4}, {"pitch": 0.4}, {"yaw": 0.6}):
            self.setUp()
            self.push(0.3, **stick)
            self.assertEqual(self.v.m.mav.commands[0][2:7], (176, 0, 1, 3, 0))      # Position mode

    def test_one_bad_reading_is_ignored(self):
        self.push(roll=1.0)
        self.push(0.3)
        self.assertEqual(self.v.m.mav.commands, [])

    def test_pilot_keeps_control_until_the_switch_moves(self):
        self.push(0.8, roll=0.5)                   # PX4 ignores the request here
        self.assertTrue(self.v._let_go())
        self.v.mode = "POSCTL"
        self.push()
        self.assertTrue(self.v._let_go())
        self.v.swc = 1000
        self.push()
        self.assertFalse(self.v._let_go())


class TestHeadings(unittest.TestCase):
    def test_heading_at_time(self):
        v = make_vehicle()
        self.assertEqual(v.heading_deg(), 0.0)
        v._headings.extend([(10.0, 5.0), (10.1, 7.0), (10.2, 9.0)])
        self.assertEqual(v.heading_deg(), 9.0)
        self.assertEqual(v.heading_deg(10.15), 7.0)
        self.assertEqual(v.heading_deg(1.0), 5.0)


if __name__ == "__main__":
    unittest.main()
