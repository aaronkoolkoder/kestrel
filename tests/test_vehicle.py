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
        self.sent = []

    def set_position_target_local_ned_send(self, *args):
        self.sent.append((time.time(), args))


def make_vehicle():
    v = object.__new__(vehicle.Vehicle)       # skip __init__: no serial port
    v.m = types.SimpleNamespace(mav=FakeMav(), target_system=1, target_component=1)
    v.mavutil = types.SimpleNamespace(mavlink=types.SimpleNamespace(MAV_FRAME_BODY_NED=8, MAV_FRAME_LOCAL_NED=1))
    v._send_lock = threading.Lock()
    v._last_sp, v._last_sp_time = None, 0.0
    v._headings = deque(maxlen=200)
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
