#!/usr/bin/env python3
"""Tests for the pictures saved in flight (vision/snapshots.py). Needs OpenCV:
  python3 tests/test_snapshots.py
"""
import contextlib
import io
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))
from snapshots import Snapshots  # noqa: E402

FRAME = np.zeros((48, 64, 3), np.uint8)


class TestSnapshots(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = os.path.join(tmp.name, "snapshots")

    def fly(self, seconds, suffix="", limit=3000, seen=lambda t: True, fps=15):
        s = Snapshots(self.dir, limit, suffix)
        with contextlib.redirect_stdout(io.StringIO()):
            for i in range(round(seconds * fps)):
                s.update(FRAME, seen(i / fps), 100 + i / fps)
        return s.dir

    def test_one_picture_a_second(self):
        self.assertEqual(len(os.listdir(self.fly(5))), 5)

    def test_extra_picture_when_lost(self):
        run = self.fly(2, seen=lambda t: t < 0.5)
        self.assertEqual(sorted(os.listdir(run)), ["00001_seen.jpg", "00002_lost.jpg", "00003_lost.jpg"])

    def test_nothing_saved_without_control(self):
        Snapshots(self.dir)
        self.assertFalse(os.path.exists(self.dir))

    def test_turret_and_follow_share_the_numbering(self):
        self.fly(1), self.fly(1, "_follow"), self.fly(1)
        self.assertEqual(sorted(os.listdir(self.dir)), ["run_001", "run_002_follow", "run_003"])

    def test_oldest_runs_deleted_beyond_the_limit(self):
        self.fly(5), self.fly(5, "_follow"), self.fly(5, limit=6)
        self.assertEqual(sorted(os.listdir(self.dir)), ["run_002_follow", "run_003"])

    def test_numbering_goes_past_999(self):
        os.makedirs(os.path.join(self.dir, "run_999"))
        self.fly(1, "_follow"), self.fly(1)
        self.assertIn("run_1000_follow", os.listdir(self.dir))
        self.assertIn("run_1001", os.listdir(self.dir))


if __name__ == "__main__":
    unittest.main()
