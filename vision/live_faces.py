#!/usr/bin/env python3
"""Live camera + face detection (and recognition, if people are enrolled) in the browser.

  python3 vision/live_faces.py --flip         # open http://raspberrypi.local:8000 on the Mac
Options: --flip (rotate 180), --port 8000, --thresh 0.6 (detector confidence)
Enrolled people (python3 vision/faces.py enroll NAME) are labelled by name; others show "face"/"Unknown".
"""
import argparse
import socketserver
import threading
import time
from http import server

import cv2
import numpy as np
from libcamera import Transform
from picamera2 import Picamera2

import faces

ap = argparse.ArgumentParser()
ap.add_argument("--flip", action="store_true")
ap.add_argument("--port", type=int, default=8000)
ap.add_argument("--thresh", type=float, default=0.6)
a = ap.parse_args()

W, H = 640, 480          # camera/display size
DW, DH = 320, 240        # detection size (faster)
SX, SY = W / DW, H / DH

detector, recognizer = faces.load_models()
detector.setScoreThreshold(a.thresh)
detector.setInputSize((DW, DH))
db = faces.load_db()
print("Enrolled:", ", ".join(db) if db else "(nobody - detection only)")

picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(
    main={"size": (W, H), "format": "RGB888"}, transform=Transform(hflip=a.flip, vflip=a.flip)))
picam2.start()

latest = {"jpg": None}
cond = threading.Condition()


def worker():
    fps, t_last = 0.0, time.time()
    last_line = None
    while True:
        frame = picam2.capture_array()          # BGR order
        small = cv2.resize(frame, (DW, DH))
        _, dets = detector.detect(small)
        labels = []
        for d in ([] if dets is None else dets):
            box = d.copy()
            box[0:14:2] *= SX                   # x coords + landmarks
            box[1:14:2] *= SY                   # y coords + landmarks
            name, color = f"face {d[-1]:.2f}", (255, 200, 0)
            if db:
                who, score = faces.identify(db, faces.embed(recognizer, frame, box))
                name = f"{who} {score:.2f}"
                color = (0, 200, 0) if who != "Unknown" else (0, 0, 255)
            faces.draw(frame, box, name, color)
            labels.append(name)
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_last, 1e-3)
        t_last = now
        cv2.putText(frame, f"{fps:.1f} fps  faces: {len(labels)}", (8, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        line = ", ".join(labels) or "no faces"
        if line.split(" ")[0] != (last_line or "").split(" ")[0] or len(labels) != len((last_line or "").split(", ")):
            print(time.strftime("%H:%M:%S"), line, flush=True)
            last_line = line
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
        with cond:
            latest["jpg"] = jpg.tobytes()
            cond.notify_all()


PAGE = b"""<html><head><title>Drone faces</title><style>body{margin:0;background:#111;color:#ddd;
font-family:sans-serif;text-align:center}img{max-width:100%;height:auto;margin-top:8px}</style></head>
<body><div>Drone camera - live face detection</div><img src="stream.mjpg"></body></html>"""


class Handler(server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", len(PAGE))
            self.end_headers()
            self.wfile.write(PAGE)
        elif self.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            try:
                while True:
                    with cond:
                        cond.wait()
                        jpg = latest["jpg"]
                    self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode())
                    self.wfile.write(jpg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass


class Server(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


threading.Thread(target=worker, daemon=True).start()
print(f"Open http://raspberrypi.local:{a.port}  (Ctrl+C to stop)", flush=True)
try:
    Server(("", a.port), Handler).serve_forever()
except KeyboardInterrupt:
    pass
finally:
    picam2.stop()
