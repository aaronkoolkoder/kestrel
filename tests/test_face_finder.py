#!/usr/bin/env python3
"""Tests for detectors.FaceFinder's close-up window, with a fake YuNet that (like the real one)
only sees faces at least 10 px wide in the image it is given:
    python3 -m unittest tests/test_face_finder.py -v
"""
import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

from detectors import FaceFinder  # noqa: E402

MIN_PX = 10


class FakeYuNet:
    """'Faces' are white rectangles on a black image."""

    def __init__(self):
        self.calls = []

    def setInputSize(self, size):
        self.size = size

    def detect(self, img):
        self.calls.append(img.shape[:2])
        mask = (cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) > 128).astype(np.uint8)
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        rows = []
        for x, y, w, h, _area in stats[1:n]:
            if w >= MIN_PX:
                r = np.zeros(15, np.float32)
                r[:4] = (x, y, w, h)
                r[4:14] = [x + 1, y + 2] * 5          # landmarks
                r[14] = 0.9
                rows.append(r)
        return 1, (np.array(rows) if rows else None)


def frame_with(*faces):
    f = np.zeros((480, 640, 3), np.uint8)
    for x, y, w, h in faces:
        f[y:y + h, x:x + w] = 255
    return f


class TestFaceFinder(unittest.TestCase):
    def test_full_frame_coordinates(self):
        ff = FaceFinder(FakeYuNet())
        (d,) = ff.find(frame_with((300, 200, 40, 48)))
        np.testing.assert_allclose(d[:4], (300, 200, 40, 48), atol=2)
        self.assertEqual(ff.last_pass, "full")

    def test_small_face_lost_without_window(self):
        ff = FaceFinder(FakeYuNet(), window=False)
        ff.focus((500, 300, 14, 17))
        self.assertEqual(ff.find(frame_with((500, 300, 14, 17))), [])   # 7 px after shrinking

    def test_window_keeps_a_small_face(self):
        yunet = FakeYuNet()
        ff = FaceFinder(yunet)
        ff.focus((500, 300, 14, 17))           # tracked from when it was nearer
        (d,) = ff.find(frame_with((500, 300, 14, 17)))
        self.assertEqual(ff.last_pass, "window")
        np.testing.assert_allclose(d[:4], (500, 300, 14, 17), atol=1)   # back in frame pixels
        np.testing.assert_allclose(d[4:14], [501, 302] * 5, atol=1)      # landmarks too (SFace needs them)
        self.assertEqual(yunet.calls[-1], (240, 320))                     # same cost as a full pass

    def test_window_clamped_at_the_edge(self):
        ff = FaceFinder(FakeYuNet())
        ff.focus((620, 460, 14, 17))
        (d,) = ff.find(frame_with((620, 460, 14, 17)))
        np.testing.assert_allclose(d[:4], (620, 460, 14, 17), atol=1)

    def test_big_face_uses_full_frame(self):
        ff = FaceFinder(FakeYuNet())
        ff.focus((200, 100, 200, 240))
        ff.find(frame_with((200, 100, 200, 240)))
        self.assertEqual(ff.last_pass, "full")

    def test_whole_frame_still_checked(self):
        # Tracking a far face on the right; someone nearer appears on the left.
        img = frame_with((560, 300, 14, 17), (40, 100, 60, 72))
        ff = FaceFinder(FakeYuNet(), full_every=5)
        passes, found_left = [], []
        for _ in range(5):
            ff.focus((560, 300, 14, 17))
            dets = ff.find(img)
            passes.append(ff.last_pass)
            found_left.append(any(d[0] < 200 for d in dets))
        self.assertEqual(passes, ["window"] * 4 + ["both"])
        self.assertEqual(found_left, [False] * 4 + [True])
        self.assertEqual(len(dets), 2)                     # far one from the window, near one from full

    def test_no_duplicates_when_both_see_it(self):
        img = frame_with((300, 220, 30, 36))               # big enough for both passes
        ff = FaceFinder(FakeYuNet(), full_every=1)
        ff.focus((300, 220, 30, 36))
        self.assertEqual(len(ff.find(img)), 1)

    def test_gives_up_after_misses(self):
        ff = FaceFinder(FakeYuNet(), miss_limit=3)
        ff.focus((500, 300, 14, 17))
        for _ in range(2):
            ff.focus(None)
        ff.find(frame_with())
        self.assertEqual(ff.last_pass, "window")           # still looking where it was
        ff.focus(None)
        ff.find(frame_with())
        self.assertEqual(ff.last_pass, "full")


if __name__ == "__main__":
    unittest.main()
