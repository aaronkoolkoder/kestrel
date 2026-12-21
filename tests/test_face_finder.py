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

    def test_new_far_face_is_found(self):
        # 14 px faces nobody is tracking yet: too small in the shrunk frame, wherever they are.
        for x, y in ((310, 230), (20, 240), (600, 235), (153, 235), (300, 20), (12, 440), (610, 10)):
            ff, img, seen = FaceFinder(FakeYuNet()), frame_with((x, y, 14, 17)), None
            for i in range(1, 60):
                dets = ff.find(img)
                if dets:
                    seen = i
                    break
                ff.focus(None)
            self.assertIsNotNone(seen, (x, y))
            np.testing.assert_allclose(dets[0][:4], (x, y, 14, 17), atol=1)
            if 130 < y < 340:
                self.assertLessEqual(seen, 8, (x, y))      # level with the camera: within ~0.5 s

    def test_near_faces_still_checked_while_searching(self):
        ff, passes = FaceFinder(FakeYuNet()), []
        for _ in range(6):
            ff.find(frame_with())
            ff.focus(None)
            passes.append(ff.last_pass)
        self.assertEqual(passes, ["full", "section"] * 3)

    def test_sections_cover_everything(self):
        for w, h in ((640, 480), (640, 360), (1296, 972)):
            seen = np.zeros((h, w), bool)
            for x, y in FaceFinder(FakeYuNet()).sections(w, h):
                self.assertTrue(0 <= x <= w - 320 and 0 <= y <= h - 240, (x, y))
                seen[y:y + 240, x:x + 320] = True
            self.assertTrue(seen.all())

    def test_face_cut_by_a_section_edge_is_left_to_the_next(self):
        # 30 px wide, half outside the middle section (x 160-480): that box would be wrong.
        ff = FaceFinder(FakeYuNet())
        self.assertEqual(ff._section(frame_with((465, 230, 30, 36)), 0), [])

    def test_impossibly_close_face_is_ignored(self):
        # A laptop "face" over most of the picture, with a real person beside it.
        img = frame_with((272, 2, 366, 395), (100, 200, 30, 36))
        self.assertEqual(len(FaceFinder(FakeYuNet()).find(img)), 2)
        (d,) = FaceFinder(FakeYuNet(), max_width=0.16).find(img)
        self.assertLess(d[0], 120)

    def confirming(self):
        return FaceFinder(FakeYuNet(), confirm=3, new_score=0.8)

    def test_new_face_needs_three_frames(self):
        ff, img, got = self.confirming(), frame_with((300, 200, 40, 48)), []
        for _ in range(4):
            dets = ff.find(img)
            got.append(len(dets))
            ff.focus(dets[0] if dets else None)
        self.assertEqual(got, [0, 0, 1, 1])

    def test_flicker_is_never_reported(self):
        # A false face seen two frames in a row, then gone, over and over.
        ff = self.confirming()
        for i in range(60):
            self.assertEqual(ff.find(frame_with((300, 200, 40, 48)) if i % 3 else frame_with()), [])
            ff.focus(None)

    def test_weak_new_face_is_not_reported(self):
        ff = FaceFinder(FakeYuNet(), confirm=3, new_score=0.95)      # the fake scores 0.9
        for _ in range(12):
            self.assertEqual(ff.find(frame_with((300, 200, 40, 48))), [])
            ff.focus(None)

    def test_far_walking_face_is_confirmed(self):
        ff, n = self.confirming(), 0
        for i in range(40):
            dets = ff.find(frame_with((200 + 5 * i, 230, 14, 17)))
            n += bool(dets)
            ff.focus(dets[0] if dets else None)
        self.assertGreater(n, 25)


    def relocking(self):
        # like the drone: strict for new faces (the fake scores 0.9 < 0.95), quick re-lock
        return FaceFinder(FakeYuNet(), confirm=3, new_score=0.95, miss_limit=3, relock_frames=30)

    def lose(self, ff, box, frames=3):
        ff.focus(box)
        for _ in range(frames):
            ff.find(frame_with())
            ff.focus(None)

    def test_lost_face_is_taken_back_at_once(self):
        ff = self.relocking()
        self.lose(ff, (300, 200, 40, 48))
        self.assertIsNone(ff.tracked)
        self.assertEqual(len(ff.find(frame_with((330, 210, 40, 48)))), 1)   # weak score, moved a bit

    def test_relock_only_near_where_it_was_lost(self):
        ff = self.relocking()
        self.lose(ff, (40, 200, 40, 48))
        for _ in range(10):
            self.assertEqual(ff.find(frame_with((560, 200, 40, 48))), [])   # other side of the frame
            ff.focus(None)

    def test_relock_ends(self):
        ff = self.relocking()
        self.lose(ff, (300, 200, 40, 48), frames=3 + 31)
        self.assertEqual(ff.find(frame_with((300, 200, 40, 48))), [])

    def test_small_lost_face_is_looked_for_closely(self):
        ff = self.relocking()
        self.lose(ff, (500, 300, 14, 17))
        dets = []
        for _ in range(4):
            dets = ff.find(frame_with((505, 300, 14, 17)))     # too small for the shrunk frame
            if dets:
                break
            ff.focus(None)
        self.assertEqual(len(dets), 1)


if __name__ == "__main__":
    unittest.main()
