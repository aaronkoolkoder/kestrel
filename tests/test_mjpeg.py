#!/usr/bin/env python3
"""Video page: no JPEG encoding while nobody watches; frames reach a viewer as soon as one
connects, and encoding stops again when they leave. Runs anywhere (no Pi needed):
    python3 -m unittest tests/test_mjpeg.py -v
"""
import os
import socket
import sys
import time
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

import mjpeg  # noqa: E402

FRAME = np.zeros((48, 64, 3), np.uint8)


def wait_for(cond, timeout=5.0, publish=False):
    end = time.time() + timeout
    while not cond() and time.time() < end:
        if publish:
            mjpeg.publish(FRAME)
        time.sleep(0.02)
    return cond()


class VideoPageTest(unittest.TestCase):
    def test_1_no_viewer_no_encoding(self):
        with mock.patch.object(mjpeg.cv2, "imencode", wraps=mjpeg.cv2.imencode) as enc:
            for _ in range(5):
                mjpeg.publish(FRAME)
        enc.assert_not_called()

    def test_2_viewer_gets_frames_and_encoding_stops_after(self):
        srv = mjpeg.start(0)                                  # any free port
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        s = socket.create_connection(("127.0.0.1", srv.server_address[1]), timeout=0.2)
        s.sendall(b"GET /stream.mjpg HTTP/1.0\r\n\r\n")
        self.assertTrue(wait_for(lambda: mjpeg._viewers == 1), "server never counted the viewer")

        buf, end = b"", time.time() + 5
        while b"\xff\xd9" not in buf and time.time() < end:  # until one whole JPEG has arrived
            mjpeg.publish(FRAME)
            try:
                buf += s.recv(65536)
            except socket.timeout:
                pass
        self.assertIn(b"Content-Type: image/jpeg", buf)
        self.assertIn(b"\xff\xd8", buf)

        s.close()                                             # viewer leaves; the next frames notice
        self.assertTrue(wait_for(lambda: mjpeg._viewers == 0, publish=True), "viewer never removed")
        with mock.patch.object(mjpeg.cv2, "imencode") as enc:
            mjpeg.publish(FRAME)
        enc.assert_not_called()


if __name__ == "__main__":
    unittest.main()
