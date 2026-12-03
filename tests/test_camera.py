#!/usr/bin/env python3
"""Step 2: check the camera works and OpenCV can read frames from it.

  python3 tests/test_camera.py          # grabs frames, saves camera_test.jpg
  python3 tests/test_camera.py --show   # live preview window (needs a monitor / VNC), q to quit
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))

import cv2

from camera import Camera

show = "--show" in sys.argv

# What the Pi's camera stack sees (libcamera-* on older images, rpicam-* on newer)
for tool in ("rpicam-hello", "libcamera-hello"):
    try:
        out = subprocess.run([tool, "--list-cameras"], capture_output=True, text=True, timeout=15)
        print(f"$ {tool} --list-cameras\n{(out.stdout + out.stderr).strip()}\n")
        break
    except FileNotFoundError:
        continue

cam = Camera()
print(f"Using camera: {cam.kind}")

time.sleep(1.0)  # let auto-exposure settle
frames, t0 = 0, time.time()
frame = None
while time.time() - t0 < 3 or show:
    f = cam.read()
    if f is None:
        print("FAIL: camera returned no frame")
        cam.close()
        sys.exit(1)
    frame = f
    frames += 1
    if show:
        cv2.imshow("camera test (q to quit)", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
fps = frames / (time.time() - t0)
cam.close()
cv2.destroyAllWindows()

h, w = frame.shape[:2]
brightness = frame.mean()
cv2.imwrite("camera_test.jpg", frame)
print(f"Frames: {frames}  (~{fps:.1f} fps)  size: {w}x{h}  mean brightness: {brightness:.0f}/255")
print("Saved camera_test.jpg — open it to check the picture.")
if brightness < 5:
    print("WARNING: image is almost black — lens cap? ribbon cable reversed?")
print("RESULT: PASS")
