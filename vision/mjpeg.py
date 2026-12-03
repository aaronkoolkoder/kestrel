"""Tiny MJPEG web server: mjpeg.start(port); mjpeg.publish(bgr_frame) for each frame.
Frames are only JPEG-encoded while someone has the stream open (~13 ms a frame on a Pi 4)."""
import socketserver
import threading
from http import server

import cv2

_latest = {"jpg": None}
_cond = threading.Condition()
_viewers = 0   # open /stream.mjpg connections; publish() skips the JPEG encode when there are none

PAGE = b"""<html><head><title>Drone camera</title><style>body{margin:0;background:#111;color:#ddd;
font-family:sans-serif;text-align:center}img{max-width:100%;height:auto;margin-top:8px}</style></head>
<body><div>Drone camera</div><img src="stream.mjpg"></body></html>"""


def publish(frame, quality=75):
    if not _viewers:
        return
    ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if ok:
        with _cond:
            _latest["jpg"] = jpg.tobytes()
            _cond.notify_all()


class _Handler(server.BaseHTTPRequestHandler):
    def do_GET(self):
        global _viewers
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
            with _cond:
                _viewers += 1
            try:
                while True:
                    with _cond:
                        _cond.wait()
                        jpg = _latest["jpg"]
                    if jpg is None:
                        continue
                    self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode())
                    self.wfile.write(jpg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                with _cond:
                    _viewers -= 1
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass


class _Server(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def start(port=8000):
    srv = _Server(("", port), _Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv
