#!/usr/bin/env python3
"""Tests for flight/pump.py with a fake pin:  python3 -m unittest tests/test_pump.py -v"""
import os
import sys
import time
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "flight"))

from pump import Pump  # noqa: E402


class TestPump(unittest.TestCase):
    def setUp(self):
        self.t, self.edges = time.monotonic(), []
        self.p = Pump(fake=True, log=lambda s: None)
        self.p.dev = types.SimpleNamespace(on=lambda: self.edge(1), off=lambda: self.edge(0), close=lambda: None)

    def edge(self, on):
        if on != (self.edges[-1][0] if self.edges else 0):
            self.edges.append((on, time.monotonic() - self.t))

    def test_burst(self):
        self.assertTrue(self.p.burst(0.2))
        self.assertFalse(self.p.burst(0.2))
        time.sleep(0.35)
        self.assertEqual([e[0] for e in self.edges], [1, 0])
        self.assertAlmostEqual(self.edges[1][1] - self.edges[0][1], 0.2, delta=0.06)

    def test_spray_is_unbroken_and_ends_when_the_caller_hangs(self):
        for _ in range(10):
            self.p.spray(0.3)
            time.sleep(0.07)
        time.sleep(0.5)
        self.assertEqual([e[0] for e in self.edges], [1, 0])
        self.assertAlmostEqual(self.edges[1][1], 0.93, delta=0.1)

    def test_stop_and_restart(self):
        self.p.spray(5)
        time.sleep(0.1)
        self.p.stop()
        time.sleep(0.05)
        self.assertEqual(self.edges[-1][0], 0)
        self.p.spray(0.1)
        time.sleep(0.05)
        self.assertEqual(self.edges[-1][0], 1)

    def test_close_switches_off_for_good(self):
        self.p.spray(5)
        time.sleep(0.05)
        self.p.close()
        self.assertEqual(self.edges[-1][0], 0)
        self.assertFalse(self.p.spray(1))


if __name__ == "__main__":
    unittest.main()
