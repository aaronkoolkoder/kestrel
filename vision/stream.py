#!/usr/bin/env python3
"""Live camera view in a web browser (MJPEG over HTTP). No OpenCV needed.

  python3 vision/stream.py            # then open http://raspberrypi.local:8000 on the Mac
  python3 vision/stream.py --flip     # rotate 180 degrees (camera mounted upside down)
  python3 vision/stream.py --size 1296x972 --port 8000
"""
import argparse
import io
import socketserver
from http import server
from threading import Condition

from libcamera import Transform
from picamera2 import Picamera2
from picamera2.encoders import MJPEGEncoder
from picamera2.outputs import FileOutput

PAGE = """<html><head><title>Drone camera</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{max-width:100%;height:auto;margin-top:8px}</style></head>
<body><div>Drone camera (live)</div><img src="stream.mjpg"></body></html>"""


class StreamingOutput(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()


class Handler(server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            content = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", len(content))
            self.end_headers()
            self.wfile.write(content)
        elif self.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            try:
                while True:
                    with output.condition:
                        output.condition.wait()
                        frame = output.frame
                    self.wfile.write(b"--FRAME\r\n")
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", len(frame))
                    self.end_headers()
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass


class Server(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


ap = argparse.ArgumentParser()
ap.add_argument("--flip", action="store_true", help="rotate 180 degrees")
ap.add_argument("--size", default="1280x720")
ap.add_argument("--port", type=int, default=8000)
a = ap.parse_args()
w, h = (int(v) for v in a.size.split("x"))

picam2 = Picamera2()
picam2.configure(picam2.create_video_configuration(
    main={"size": (w, h)}, transform=Transform(hflip=a.flip, vflip=a.flip)))
output = StreamingOutput()
picam2.start_recording(MJPEGEncoder(), FileOutput(output))
print(f"Streaming {w}x{h} -> open http://raspberrypi.local:{a.port}  (Ctrl+C to stop)")
try:
    Server(("", a.port), Handler).serve_forever()
except KeyboardInterrupt:
    pass
finally:
    picam2.stop_recording()
