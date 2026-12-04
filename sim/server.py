"""HTTP for the sim: /frame.jpg serves the camera view to turret_sim.py; / is a viewer page
with the camera, a top-down map and live stats; /fire is called by the simulated pump."""
import json
import socketserver
import threading
import time
from http import server
from urllib.parse import parse_qs, urlparse

PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>Kestrel virtual sim</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
.wrap{display:flex;gap:12px;padding:12px;flex-wrap:wrap}img{border:1px solid #333;background:#000}
pre{margin:0;padding:12px;white-space:pre-wrap}h3{margin:12px 12px 0}</style></head><body>
<h3>Kestrel virtual sim</h3><div class="wrap">
<div><div>turret.py's view (boxes, crosshair, status)</div><img id="cam" width="640" height="480"></div>
<div><div>Map (north up)</div><img id="map" width="480" height="480"></div></div>
<pre id="stats">waiting...</pre>
<script>
function tick(){
  const c=document.getElementById('cam');c.onerror=()=>{c.src='frame.jpg?raw=1&t='+Date.now()};
  c.src='turret.jpg?t='+Date.now();
  document.getElementById('map').src='map.jpg?t='+Date.now();
  fetch('stats').then(r=>r.json()).then(s=>{document.getElementById('stats').textContent=s.text}).catch(()=>{});
}
setInterval(tick, 200);</script></body></html>"""


class Hub:
    def __init__(self):
        self.cond = threading.Condition()
        self.seq = 0
        self.frame_jpg = None
        self.map_jpg = None
        self.stats_text = ""
        self.turret_jpg = None      # turret.py's annotated view, posted by turret_sim.py
        self.turret_t = 0.0
        self.on_fire = None
        self.config = {}

    def publish(self, frame_jpg, map_jpg, stats_text):
        with self.cond:
            self.seq += 1
            self.frame_jpg, self.map_jpg, self.stats_text = frame_jpg, map_jpg, stats_text
            self.cond.notify_all()


def start(hub, port):
    class Handler(server.BaseHTTPRequestHandler):
        def _send(self, body, ctype, extra=None):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path in ("/", "/index.html"):
                return self._send(PAGE, "text/html")
            if u.path == "/frame.jpg":
                after = int(q.get("after", ["-1"])[0])
                with hub.cond:   # long-poll: wait for a frame newer than `after`
                    hub.cond.wait_for(lambda: hub.frame_jpg is not None and hub.seq > after, timeout=2.0)
                    body, seq = hub.frame_jpg, hub.seq
                if body is None:
                    self.send_error(503, "no frame yet")
                    return
                return self._send(body, "image/jpeg", {"X-Seq": str(seq)})
            if u.path == "/map.jpg" and hub.map_jpg is not None:
                return self._send(hub.map_jpg, "image/jpeg")
            if u.path == "/turret.jpg" and hub.turret_jpg is not None:
                return self._send(hub.turret_jpg, "image/jpeg")
            if u.path == "/config":
                return self._send(json.dumps(hub.config).encode(), "application/json")
            if u.path == "/stats":
                return self._send(json.dumps({"text": hub.stats_text}).encode(), "application/json")
            self.send_error(404)

        def do_POST(self):
            u = urlparse(self.path)
            if u.path == "/turret.jpg":
                n = int(self.headers.get("Content-Length", 0))
                hub.turret_jpg, hub.turret_t = self.rfile.read(n), time.time()
                return self._send(b"ok", "text/plain")
            if u.path == "/fire":
                n = int(self.headers.get("Content-Length", 0))
                info = json.loads(self.rfile.read(n) or b"{}")
                if hub.on_fire:
                    hub.on_fire(info.get("seconds", 0.3))
                return self._send(b"ok", "text/plain")
            self.send_error(404)

        def log_message(self, *args):
            pass

    class Server(socketserver.ThreadingMixIn, server.HTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    srv = Server(("127.0.0.1", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv
