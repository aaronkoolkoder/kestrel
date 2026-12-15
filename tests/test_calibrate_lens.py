#!/usr/bin/env python3
"""Tests calibrate_lens.py on pictures of a checkerboard drawn through a known wide lens:
    python3 -m unittest tests/test_calibrate_lens.py -v
"""
import os
import sys
import tempfile
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

import calibrate_lens as cl  # noqa: E402

W, H = 640, 480
K = np.array([[330.0, 0, 326.0], [0, 330.0, 236.0], [0, 0, 1]])
D = np.array([-0.10, 0.01, 0.0, 0.0, 0.0])
_px = np.stack(np.meshgrid(np.arange(W), np.arange(H)), axis=-1).reshape(-1, 1, 2).astype(np.float64)
ITER = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-9)
RAYS = cv2.undistortPointsIter(_px, K, D, None, None, ITER).reshape(-1, 2)
RAYS = np.column_stack([RAYS, np.ones(len(RAYS))])


def picture(dist, turn, tilt, side=0.0, up=0.0):
    """Board `dist` squares away; camera moved by side/up squares, then turned (deg, + = right)
    and tilted (deg, + = up) from looking straight ahead."""
    a, b = np.radians(turn), np.radians(tilt)
    Ry = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    Rx = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    d = RAYS @ (Ry @ Rx).T
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(d[:, 2] > 1e-6, dist / d[:, 2], np.nan)
    x, y = side + s * d[:, 0] + 5.0, -up + s * d[:, 1] + 3.5           # in squares from the board's corner
    inside = (x >= 0) & (x < 10) & (y >= 0) & (y < 7)
    black = inside & ((np.floor(np.nan_to_num(x)) + np.floor(np.nan_to_num(y))) % 2 == 0)
    img = np.where(black, 30, 225).astype(np.uint8).reshape(H, W)
    img = cv2.GaussianBlur(img, (3, 3), 0.8)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


VIEWS = [(d, t, u, 0, 0) for d in (10, 13) for t in (-24, 0, 24) for u in (-16, 0, 16)] + \
        [(9, -35, 0, 7, 0), (9, 35, 0, -7, 0), (9, 0, -30, 0, 6), (9, 0, 30, 0, -6),
         (10, -25, -20, 6, 5), (10, 25, 20, -6, -5)]


class TestCalibrateLens(unittest.TestCase):
    def test_finds_the_lens(self):
        with tempfile.TemporaryDirectory() as d:
            for i, v in enumerate(VIEWS, 1):
                cv2.imwrite(os.path.join(d, f"view_{i:03d}.png"), picture(*v))
            lens = cl.solve(d)
        self.assertGreaterEqual(lens["views"], 18)
        self.assertLess(lens["rms_px"], 0.5)
        for x, y in ((326, 236), (60, 236), (600, 236), (120, 80), (560, 420)):
            p = cv2.undistortPointsIter(np.array([[[x, y]]], float), K, D, None, None, ITER)[0, 0]
            for got, true in zip(cl.angle_at(lens, x, y), np.degrees(np.arctan(p))):
                self.assertAlmostEqual(got, true, delta=0.5)

    def test_hint_directions(self):
        # Turning the camera right puts the board on the left of the picture; tilting down, at the top.
        size = (W, H)
        right = cl.find_board(cv2.cvtColor(picture(13, 24, 0), cv2.COLOR_BGR2GRAY))
        down = cl.find_board(cv2.cvtColor(picture(13, 0, -16), cv2.COLOR_BGR2GRAY))
        self.assertEqual(cl.cell(right, *size), (1, 0))
        self.assertEqual(cl.cell(down, *size), (0, 1))
        col = cl.Collector(W, H)
        mid = cl.find_board(cv2.cvtColor(picture(13, 0, 0), cv2.COLOR_BGR2GRAY))
        col.kept = [mid] * cl.PER_CELL
        self.assertIn("turn it RIGHT", col.hint())
        col.kept += [right] * cl.PER_CELL
        self.assertIn("turn it LEFT", col.hint())

    def test_keeps_only_still_new_views(self):
        col = cl.Collector(W, H)
        a = cl.find_board(cv2.cvtColor(picture(13, 0, 0), cv2.COLOR_BGR2GRAY))
        self.assertEqual([col.update(a), col.update(a), col.update(a)], [False, True, False])
        self.assertFalse(col.update(a + 60))           # still moving
        self.assertTrue(col.update(a + 60))            # stopped somewhere new
        self.assertFalse(col.update(None))


if __name__ == "__main__":
    unittest.main()
