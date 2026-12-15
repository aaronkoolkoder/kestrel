#!/usr/bin/env python3
"""Measure how the camera's lens bends the picture, using a checkerboard shown on a monitor.

  1. On the Pi:   sudo systemctl stop turret && python3 vision/calibrate_lens.py capture ~/calib
  2. On the PC:   open http://raspberrypi.local:8000 (press F11). It shows the checkerboard and
                  says where to point the camera. Pictures are saved by themselves whenever the
                  whole board is in view, the camera is still, and the view is a new one.
  3. Anywhere:    python3 vision/calibrate_lens.py solve ~/calib   -> ~/calib/lens.json

The size of the squares doesn't matter: lens angles don't depend on it.
"""
import argparse
import glob
import json
import math
import os
import sys
import threading
import time
from http import server

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

COLS, ROWS = 9, 6          # inner corners of the board (10 x 7 squares)
PER_CELL = 2               # pictures wanted with the board in each ninth of the image
TILTED = 6                 # of all pictures, how many must see the board at a slant
SPLIT = (0.40, 0.60)       # borders of the 3x3 cells, as fractions of the image


def find_board(gray, fast=True):
    """Corner pixels (54 x 2, row by row), or None if the whole board isn't visible."""
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    if fast:
        flags |= cv2.CALIB_CB_FAST_CHECK
    ok, c = cv2.findChessboardCorners(gray, (COLS, ROWS), flags=flags)
    return c.reshape(-1, 2) if ok else None


def find_board_live(gray):
    """find_board, with a second try on a contrast-stretched picture (dim room, slight blur)."""
    c = find_board(gray)
    return c if c is not None else find_board(cv2.createCLAHE(3.0, (8, 8)).apply(gray))


def outline(c):
    return np.array([c[0], c[COLS - 1], c[-1], c[-COLS]])


def slant(c):
    """1.0 = seen square-on; bigger = one side of the board is nearer than the other."""
    p = outline(c)
    s = [float(np.linalg.norm(p[i] - p[(i + 1) % 4])) for i in range(4)]
    return max(s[0] / s[2], s[2] / s[0], s[1] / s[3], s[3] / s[1])


def cell(c, w, h):
    x, y = c.mean(axis=0)
    return (sum(y / h > s for s in SPLIT), sum(x / w > s for s in SPLIT))     # row, column


class Collector:
    """Decides which views to keep."""

    def __init__(self, w, h):
        self.w, self.h = w, h
        self.kept, self.prev = [], None

    def add(self, c):
        self.kept.append(c)

    def count(self, rc):
        return sum(cell(c, self.w, self.h) == rc for c in self.kept)

    def tilted(self):
        return sum(slant(c) > 1.12 for c in self.kept)

    def update(self, c):
        """Call for every frame. True = save this one."""
        prev, self.prev = self.prev, c
        if c is None or prev is None:
            return False
        p, q = outline(c), outline(prev)
        if np.abs(p - q).max() > 3.0:                                   # moving: would be blurred
            return False
        if any(np.abs(p - outline(k)).max() < 0.05 * self.w for k in self.kept):
            return False                                                # nearly the same view again
        self.add(c)
        return True

    def grid(self):
        return [[min(self.count((r, k)), PER_CELL) for k in range(3)] for r in range(3)]

    def done(self):
        return self.tilted() >= TILTED and all(n >= PER_CELL for row in self.grid() for n in row)

    def target(self):
        """Next (row, column) of the picture that needs the board, or None."""
        order = [(1, 1), (1, 0), (1, 2), (0, 1), (2, 1), (0, 0), (0, 2), (2, 0), (2, 2)]
        return next((rc for rc in order if self.count(rc) < PER_CELL), None)

    def hint(self):
        """What to do with the camera next."""
        if self.target():
            r, k = self.target()
            # board on the left of the picture = camera pointing to the right of the board
            move = [["tilt it DOWN", "", "tilt it UP"][r], ["turn it RIGHT", "", "turn it LEFT"][k]]
            move = " and ".join(m for m in move if m)
            return f"Aim at the board, then {move}: blue dot into the green box" if move \
                else "Point the camera straight at the board"
        if self.tilted() < TILTED:
            return "Move the camera to one side, or higher, and aim back at the board at an angle"
        return "All done!"


# ---------------- capture: web page with the board + status ----------------
PAGE = """<html><head><title>Lens calibration</title><style>
body{margin:0;background:#fff;overflow:hidden;font-family:sans-serif;color:#555}
#b{display:block;margin:0 auto}#s{position:fixed;bottom:0;left:0;right:0;text-align:center;font-size:26px;
padding:8px}#n{font-weight:bold;color:#06c}</style></head><body><canvas id=b></canvas>
<svg id=m viewBox="0 0 640 480" style="position:fixed;right:1%%;top:30%%;width:17%%;border:2px solid #bbb">
<rect id=g fill="#9e9" /><polygon id=q fill="none" stroke="#06c" stroke-width=8 /><circle id=c r=22 fill="#06c" /></svg>
<div id=s><span id=n></span> <span id=t>Starting...</span></div><script>
const C=%d,R=%d,cv=document.getElementById('b');
function draw(){const W=innerWidth,H=innerHeight-60,d=devicePixelRatio||1;
const s=Math.floor(Math.min(W*0.6/(C+1),H/(R+2.2))*d);cv.width=W*d;cv.height=H*d;
cv.style.width=W+'px';cv.style.height=H+'px';const g=cv.getContext('2d');g.fillStyle='#fff';
g.fillRect(0,0,cv.width,cv.height);const x=Math.floor((cv.width-s*(C+1))/2),y=Math.floor((cv.height-s*(R+1))/2);
g.fillStyle='#000';for(let r=0;r<=R;r++)for(let c=0;c<=C;c++)if((r+c)%%2==0)g.fillRect(x+c*s,y+r*s,s,s);}
onresize=draw;draw();
async function tick(){try{const j=await(await fetch('status',{cache:'no-store'})).json();
n.textContent=j.saved+' saved';t.textContent=(j.seen?'':'(can\\'t see the whole board) ')+j.hint;
show(j);document.body.style.background=j.done?'#bfb':'#fff';}catch(e){t.textContent='No connection to the Pi';}
setTimeout(tick,300);}
const E=i=>document.getElementById(i),X=[0,256,384,640],Y=[0,192,288,480];
function show(j){const g=E('g'),a=j.target;g.style.display=a?'':'none';if(a){g.setAttribute('x',X[a[1]]);
g.setAttribute('y',Y[a[0]]);g.setAttribute('width',X[a[1]+1]-X[a[1]]);g.setAttribute('height',Y[a[0]+1]-Y[a[0]]);}
const col=j.seen?'#06c':'#ccc';E('q').setAttribute('stroke',col);E('c').setAttribute('fill',col);
if(j.quad){E('q').setAttribute('points',j.quad.map(p=>p[0]*640+','+p[1]*480).join(' '));
E('c').setAttribute('cx',j.dot[0]*640);E('c').setAttribute('cy',j.dot[1]*480);}}
const n=document.getElementById('n'),t=document.getElementById('t');tick();
</script></body></html>""" % (COLS, ROWS)
status = {"saved": 0, "seen": False, "hint": "Starting the camera...", "done": False,
          "target": None, "quad": None, "dot": None}


class Handler(server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.split("?")[0] == "/status":
            body, kind = json.dumps(status).encode(), "application/json"
        elif self.path == "/":
            body, kind = PAGE.encode(), "text/html; charset=utf-8"
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def capture(folder, port, width, height, flip, source):
    from camera import Camera, CameraStalled
    os.makedirs(folder, exist_ok=True)
    got = Collector(width, height)
    files = sorted(glob.glob(os.path.join(folder, "view_*.png")))
    for f in files:                                       # carry on after a restart
        c = find_board(cv2.imread(f, cv2.IMREAD_GRAYSCALE))
        if c is not None:
            got.add(c)
    n = 1 + max([int(os.path.basename(f)[5:-4]) for f in files], default=0)
    srv = server.ThreadingHTTPServer(("", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    cam = Camera(width, height, flip=flip, source=source)
    print(f"Camera: {cam.kind}. Open http://raspberrypi.local:{port}", flush=True)
    last_look = 0.0
    try:
        while not got.done():
            try:
                frame = cam.read()
            except CameraStalled as e:
                print(f"{e}: restarting", flush=True)
                srv.server_close()
                os.execv(sys.executable, [sys.executable] + sys.argv)
            if frame is None:
                break
            c = find_board_live(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            if c is not None:
                wh = np.array([width, height])
                status.update(quad=(outline(c) / wh).tolist(), dot=(c.mean(axis=0) / wh).tolist())
            if time.time() - last_look > 1:
                last_look = time.time()
                cv2.imwrite(os.path.join(folder, "latest.jpg"), frame)      # for checking from outside
            if got.update(c):
                cv2.imwrite(os.path.join(folder, f"view_{n:03d}.png"), frame)
                n += 1
                print(f"saved {len(got.kept)}  grid {got.grid()}  tilted {got.tilted()}", flush=True)
            status.update(saved=len(got.kept), seen=c is not None, hint=got.hint(), target=got.target())
        status.update(hint="All done! You can put the drone down.", done=got.done())
        print("DONE" if got.done() else "stopped early", flush=True)
        time.sleep(5 if source is None else 0)            # let the page show it
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()


# ---------------- solve ----------------
def solve_corners(views, size):
    """Fit the lens model (pinhole + radial bending). Returns dict with K, D, rms (px), views used."""
    obj = np.zeros((COLS * ROWS, 3), np.float32)
    obj[:, :2] = np.mgrid[0:COLS, 0:ROWS].T.reshape(-1, 2)
    views = [np.asarray(v, np.float32).reshape(-1, 2) for v in views]
    flags = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3
    while True:
        rms, K, D, rv, tv = cv2.calibrateCamera([obj] * len(views), views, size, None, None, flags=flags)
        errs = []
        for v, r, t in zip(views, rv, tv):
            p, _ = cv2.projectPoints(obj, r, t, K, D)
            errs.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - v) ** 2, axis=1)))))
        worst = int(np.argmax(errs))
        if errs[worst] > max(1.0, 2.5 * float(np.median(errs))) and len(views) > 10:
            views.pop(worst)                              # a blurred or misread picture
            continue
        reach = max(float(np.linalg.norm(v - K[:2, 2], axis=1).max()) for v in views)
        return {"size": list(size), "K": K.tolist(), "D": D.ravel().tolist(), "rms_px": float(rms),
                "views": len(views), "checked_radius_px": reach}


def angle_at(lens, x, y):
    """(degrees right, degrees down) of a pixel, seen from the lens."""
    p = cv2.undistortPointsIter(np.array([[[x, y]]], np.float64), np.array(lens["K"]), np.array(lens["D"]),
                                None, None, (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-9))
    return tuple(math.degrees(math.atan(v)) for v in p[0, 0])


def solve(folder):
    views, size = [], None
    for f in sorted(glob.glob(os.path.join(folder, "view_*.png"))):
        g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        size = (g.shape[1], g.shape[0])
        c = find_board(g, fast=False)
        if c is None:
            print("no board in", os.path.basename(f))
            continue
        gap = min(np.linalg.norm(np.diff(c.reshape(ROWS, COLS, 2), axis=1), axis=2).min(),
                  np.linalg.norm(np.diff(c.reshape(ROWS, COLS, 2), axis=0), axis=2).min())
        r = int(np.clip(gap * 0.35, 2, 7))                # search window must not reach the next corner
        c = cv2.cornerSubPix(g, c.reshape(-1, 1, 2).astype(np.float32), (r, r), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-3))
        views.append(c.reshape(-1, 2))
    if len(views) < 8:
        raise SystemExit(f"Only {len(views)} usable pictures: need at least 8.")
    lens = solve_corners(views, size)
    w, h = size
    cy, cx = lens["K"][1][2], lens["K"][0][2]
    left, right = angle_at(lens, 0, cy)[0], angle_at(lens, w, cy)[0]
    up, down = angle_at(lens, cx, 0)[1], angle_at(lens, cx, h)[1]
    lens.update(hfov_deg=right - left, vfov_deg=down - up)
    print(f"{lens['views']} of {len(views)} pictures used, fit error {lens['rms_px']:.2f} px (under 0.5 is good)")
    print(f"View: {left:.1f} to {right:+.1f} deg across ({right - left:.1f}), {down - up:.1f} deg high")
    # How far off is the plain --hfov sum in aim.bearing_deg?
    half = math.tan(math.radians(lens["hfov_deg"] / 2))
    off = max(abs(math.degrees(math.atan((x - w / 2) / (w / 2) * half)) - angle_at(lens, x, cy)[0])
              for x in range(0, w + 1, 20))
    lens["hfov_worst_error_deg"] = off
    print(f"Use --hfov {lens['hfov_deg']:.1f}: at most {off:.1f} deg off anywhere across the picture")
    print(f"Centre of the lens at pixel ({cx:.1f}, {cy:.1f}); checked out to {lens['checked_radius_px']:.0f} px from it")
    with open(os.path.join(folder, "lens.json"), "w") as fh:
        json.dump(lens, fh, indent=1)
    return lens


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["capture", "solve"])
    ap.add_argument("folder")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--width", type=int, default=640, help="must match what turret.py uses")
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--flip", action="store_true")
    ap.add_argument("--source", help="video file instead of the camera (testing)")
    a = ap.parse_args()
    if a.what == "capture":
        capture(a.folder, a.port, a.width, a.height, a.flip, a.source)
    else:
        solve(a.folder)
