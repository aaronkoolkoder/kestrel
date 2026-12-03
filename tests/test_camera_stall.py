#!/usr/bin/env python3
"""Camera watchdog: a Pi camera that stops giving frames makes read() raise CameraStalled
instead of hanging turret.py forever. Runs anywhere (no Pi needed):
    python3 -m unittest tests/test_camera_stall.py -v
"""
import concurrent.futures
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

from camera import Camera, CameraStalled  # noqa: E402


class OldJob:
    """Picamera2 0.3.12 (Pi OS Bookworm): get_result() takes no timeout."""
    def __init__(self, future):
        self._future = future

    def get_result(self):
        return self._future.result()


class NewJob(OldJob):
    """Newer Picamera2: get_result(timeout=...)."""
    def get_result(self, timeout=None):
        return self._future.result(timeout)


class FakePicam:
    def __init__(self, job_cls, frame=None):
        self.job_cls, self.frame, self.stopped = job_cls, frame, False

    def capture_array(self, wait=None):
        assert wait is False, "read() must not block inside Picamera2"
        fut = concurrent.futures.Future()
        if self.frame is not None:
            fut.set_result(self.frame)
        return self.job_cls(fut)

    def stop(self):
        self.stopped = True

    def close(self):
        pass


def fake_camera(picam):
    cam = Camera.__new__(Camera)          # skip opening real hardware
    cam.picam, cam.cap, cam.flip, cam.kind = picam, None, False, "fake"
    cam.stalled, cam.got_frame = False, False
    return cam


class CameraStallTest(unittest.TestCase):
    def test_frames_pass_through(self):
        for job_cls in (OldJob, NewJob):
            cam = fake_camera(FakePicam(job_cls, frame="FRAME"))
            self.assertEqual(cam.read(timeout=0.1), "FRAME")
            self.assertTrue(cam.got_frame)

    def test_stall_raises_instead_of_hanging(self):
        for job_cls in (OldJob, NewJob):
            cam = fake_camera(FakePicam(job_cls))
            t = time.time()
            with self.assertRaises(CameraStalled):
                cam.read(timeout=0.1)
            self.assertLess(time.time() - t, 1.0)
            self.assertTrue(cam.stalled)

    def test_close_does_not_stop_a_stalled_camera(self):
        picam = FakePicam(OldJob)
        cam = fake_camera(picam)
        with self.assertRaises(CameraStalled):
            cam.read(timeout=0.05)
        cam.close()
        self.assertFalse(picam.stopped)

    def test_close_stops_a_healthy_camera(self):
        picam = FakePicam(OldJob, frame="FRAME")
        cam = fake_camera(picam)
        cam.read(timeout=0.1)
        cam.close()
        self.assertTrue(picam.stopped)


if __name__ == "__main__":
    unittest.main()
