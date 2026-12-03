#!/usr/bin/env python3
"""Step 1: check that OpenCV is installed and has what the face scripts need."""
import os
import sys

ok = True

try:
    import cv2
    import numpy as np
except ImportError as e:
    sys.exit(f"FAIL: {e}\n  -> run: bash scripts/setup.sh")

print(f"OpenCV version : {cv2.__version__}")
print(f"NumPy version  : {np.__version__}")
print(f"Python         : {sys.version.split()[0]}")

# Basic image ops
img = np.zeros((240, 320, 3), np.uint8)
cv2.rectangle(img, (40, 40), (280, 200), (0, 255, 0), 3)
cv2.putText(img, "OpenCV OK", (70, 130), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
edges = cv2.Canny(gray, 50, 150)
cv2.imwrite("opencv_test.png", img)
print(f"Image ops      : OK (edges found: {int((edges > 0).sum())} px) -> opencv_test.png")

# Face APIs
for name in ("FaceDetectorYN", "FaceRecognizerSF"):
    has = hasattr(cv2, name)
    ok &= has
    print(f"cv2.{name:<16}: {'OK' if has else 'MISSING (need OpenCV >= 4.5.4)'}")

# Model files
here = os.path.dirname(os.path.abspath(__file__))
for m in ("face_detection_yunet_2022mar.onnx", "face_detection_yunet_2023mar.onnx",
          "face_recognition_sface_2021dec.onnx"):
    p = os.path.join(here, "..", "vision", "models", m)
    exists = os.path.isfile(p) and os.path.getsize(p) > 10_000
    print(f"model {m:<38}: {'OK' if exists else 'missing'}")

print("\nRESULT:", "PASS" if ok else "FAIL")
