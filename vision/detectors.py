"""Target detectors for turret.py. Each returns a list of targets:
    (x, y, w, h, score, label)   in full-frame pixel coordinates.

  PersonDetector  Ultralytics YOLO11n, person class only. Needs 64-bit Pi OS:
                    pip install ultralytics "numpy<2" --break-system-packages
                    yolo export model=yolo11n.pt format=ncnn imgsz=320   (much faster on a Pi)
  FaceDetector    OpenCV YuNet (models/ folder), optional SFace names. Works on 32-bit Pi OS.
                  Uses FaceFinder's close-up window: call focus(target) once a frame.
"""
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


class PersonDetector:
    def __init__(self, model=None, imgsz=320, conf=0.4):
        try:
            from ultralytics import YOLO
        except ImportError:
            raise SystemExit("ultralytics is not installed. On a 64-bit Pi:\n"
                             "  pip install ultralytics \"numpy<2\" --break-system-packages\n"
                             "Or use faces instead:  --detect face")
        if model is None:
            ncnn = os.path.join(HERE, "yolo11n_ncnn_model")
            model = ncnn if os.path.isdir(ncnn) else "yolo11n.pt"  # .pt downloads automatically
        print(f"Person detector: {model} @ {imgsz}px", flush=True)
        self.model = YOLO(model, task="detect")
        self.imgsz, self.conf = imgsz, conf

    def detect(self, frame):
        res = self.model(frame, imgsz=self.imgsz, conf=self.conf, classes=[0], verbose=False)[0]
        out = []
        for (x1, y1, x2, y2), s in zip(res.boxes.xyxy.tolist(), res.boxes.conf.tolist()):
            out.append((x1, y1, x2 - x1, y2 - y1, s, f"person {s:.2f}"))
        return out


def _iou(a, b):
    ix = max(0.0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = a[2] * a[3] + b[2] * b[3] - inter
    return inter / union if union > 0 else 0.0


class FaceFinder:
    """YuNet with a close-up window, so faces can be found and followed about twice as far.

    YuNet needs a face about 10 px wide in the image it is given. Shrinking the whole
    640x480 frame to 320x240 (to keep it at ~48 ms on a Pi 4) halves every face, so faces
    under ~20 px (beyond ~2.5 m with our 90 deg lens) are lost. While a small face is being tracked,
    this instead cuts a 320x240 window out of the FULL-resolution frame around it: same
    cost, twice the detail, so the face stays visible to ~10 px (~5 m). The whole frame is
    still checked every `full_every` frames (merged with the window), and as soon as the
    tracked face is lost for `miss_limit` frames, so new or nearer people aren't missed.

    While nobody is tracked, every other frame searches one full-resolution section of the
    frame instead of the shrunk whole, so new people are spotted about twice as far away too.
    The sections overlap; those level with the camera (where far faces are) come up most.

    Anything wider than `max_width` (fraction of the frame) is ignored: nobody is that close,
    it's a false face (YuNet took a laptop on a desk for a face filling the picture).

    A new face is only reported once it has scored `new_score` and then been seen again until
    it was in `confirm` frames in a row. False faces (patterns, shoes) score low and flicker:
    on a cluttered desk 106 of 108 lasted 1-2 frames, while real faces score ~1.0 out to 4 m.

    Re-lock: for `relock_frames` after the tracked face is lost, a face near where it was lost
    (within `relock_dist` of the frame width, about the same size) is reported straight away at
    the detector's own threshold, without `new_score` or `confirm`. In flight, faces in bright sun
    scored only ~0.7, so a lost face often took 5-13 s to pass the 0.8 new-face test again.
    Meanwhile every other frame looks closely (full resolution) around where it was lost.

      find(frame)  -> YuNet rows (x, y, w, h, 10 landmark coords, score) in frame pixels
      focus(box)   -> tell it which face you're tracking (x, y, w, h) or None; once a frame
    """

    def __init__(self, detector, det_size=(320, 240), window=True, max_face=0.2, full_every=5, miss_limit=3,
                 max_width=None, confirm=1, new_score=0.0, relock_frames=0, relock_dist=0.3):
        self.det, self.det_size = detector, det_size
        self.window, self.max_face = window, max_face
        self.full_every, self.miss_limit, self.max_width = full_every, miss_limit, max_width
        self.confirm, self.new_score = confirm, new_score
        self.relock_frames, self.relock_dist = relock_frames, relock_dist
        self.lost = None          # ((cx, cy, w), frame number) of the face we just lost
        self.new = None           # [(cx, cy, w), frames seen] of a face not confirmed yet
        self.tracked = None       # (cx, cy, w) of the face being followed, frame pixels
        self.misses = 0
        self.n = 0
        self.searched = 0         # frames searched since nobody was tracked
        self.last_pass = "full"   # "full", "section", "window" or "both"

    def focus(self, box):
        if box is None:
            self.misses += 1
            if self.misses >= self.miss_limit and self.tracked is not None:
                self.lost = (self.tracked, self.n)
                self.tracked = None
        else:
            x, y, w, h = (float(v) for v in box[:4])
            self.tracked, self.misses = (x + w / 2, y + h / 2, w), 0
            self.searched, self.new, self.lost = 0, None, None

    def _relocking(self):
        if self.lost is not None and self.n - self.lost[1] > self.relock_frames:
            self.lost = None
        return self.lost is not None

    def _run(self, img, sx, sy, ox, oy):
        self.det.setInputSize((img.shape[1], img.shape[0]))
        _, dets = self.det.detect(img)
        out = []
        for d in ([] if dets is None else dets):
            box = np.array(d, dtype=np.float32)
            box[0:14:2] *= sx                 # x, w and landmark x's
            box[1:14:2] *= sy                 # y, h and landmark y's
            box[0:14:2][[0, 2, 3, 4, 5, 6]] += ox      # x and landmark x's (not w)
            box[1:14:2][[0, 2, 3, 4, 5, 6]] += oy      # y and landmark y's (not h)
            out.append(box)
        return out

    def _full(self, frame):
        h, w = frame.shape[:2]
        dw, dh = self.det_size
        return self._run(cv2.resize(frame, (dw, dh)), w / dw, h / dh, 0, 0)

    def _cut(self, frame, x0, y0):
        dw, dh = self.det_size
        return self._run(np.ascontiguousarray(frame[y0:y0 + dh, x0:x0 + dw]), 1.0, 1.0, x0, y0)

    def _close_up(self, frame, centre=None):
        h, w = frame.shape[:2]
        dw, dh = min(self.det_size[0], w), min(self.det_size[1], h)
        cx, cy, _ = centre or self.tracked or self.new[0]
        return self._cut(frame, int(min(max(cx - dw / 2, 0), w - dw)), int(min(max(cy - dh / 2, 0), h - dh)))

    def sections(self, w, h):
        """Search order: top-left corners of half-overlapping det_size sections covering the
        frame. After each run along the middle row comes one section from another row."""
        def starts(size, part):
            n = max(0, -(-2 * (size - part) // part)) + 1
            return [int(v) for v in np.linspace(0, max(0, size - part), n)]
        dw, dh = self.det_size
        xs, ys = starts(w, dw), starts(h, dh)
        xs.sort(key=lambda x: abs(x + dw / 2 - w / 2))
        ys.sort(key=lambda y: abs(y + dh / 2 - h / 2))
        middle = [(x, ys[0]) for x in xs]
        others = [(x, y) for x in xs for y in ys[1:]]
        return [s for o in others for s in middle + [o]] or middle

    def _section(self, frame, i):
        h, w = frame.shape[:2]
        order = self.sections(w, h)
        x0, y0 = order[i % len(order)]
        x1, y1 = x0 + self.det_size[0], y0 + self.det_size[1]
        # A face cut off by the section's edge gives a wrong box: a neighbouring section has it whole.
        return [d for d in self._cut(frame, x0, y0)
                if (d[0] > x0 + 1 or x0 == 0) and (d[1] > y0 + 1 or y0 == 0)
                and (d[0] + d[2] < x1 - 1 or x1 >= w) and (d[1] + d[3] < y1 - 1 or y1 >= h)]

    def find(self, frame):
        if self.tracked is not None or self.confirm <= 1:
            return self._plausible(self._find(frame), frame)
        if self.new is None:                              # searching
            found = self._plausible(self._find(frame), frame)
            if self._relocking():
                (lx, ly, lw), _ = self.lost
                back = [d for d in found if abs(d[0] + d[2] / 2 - lx) < self.relock_dist * frame.shape[1]
                        and 0.5 < d[2] / lw < 2]
                if back:
                    self.lost = None
                    return found          # the face we lost: the caller focus()es it again
            dets = [d for d in found if d[14] >= self.new_score]
            if dets:
                d = max(dets, key=lambda d: d[2] * d[3])
                self.new = [(d[0] + d[2] / 2, d[1] + d[3] / 2, d[2]), 1]
            return []
        (cx, cy, w), seen = self.new                      # look again at the same spot
        small = self.window and w < self.max_face * frame.shape[1]
        self.last_pass = "window" if small else "full"
        dets = self._plausible(self._close_up(frame) if small else self._full(frame), frame)
        same = [d for d in dets if abs(d[0] + d[2] / 2 - cx) < 1.5 * w and abs(d[1] + d[3] / 2 - cy) < 1.5 * w
                and 0.5 < d[2] / w < 2]
        if not same:
            self.new = None
            return []
        d = max(same, key=lambda d: d[14])
        self.new = [(d[0] + d[2] / 2, d[1] + d[3] / 2, d[2]), seen + 1]
        if seen + 1 < self.confirm:
            return []
        self.new = None       # confirmed: the caller now calls focus() if it wants this one
        return dets

    def _plausible(self, dets, frame):
        return [d for d in dets if d[2] <= self.max_width * frame.shape[1]] if self.max_width else dets

    def _find(self, frame):
        self.n += 1
        h, w = frame.shape[:2]
        if self.window and self.tracked is None and w > self.det_size[0] and h > self.det_size[1]:
            self.searched += 1
            if self._relocking() and self.searched % 2 == 1 and self.lost[0][2] < self.max_face * w:
                self.last_pass = "window"
                return self._close_up(frame, self.lost[0])
            if self.searched % 2 == 0:
                self.last_pass = "section"
                return self._section(frame, self.searched // 2 - 1)
        use_window = (self.window and self.tracked is not None and self.tracked[2] < self.max_face * w)
        if not use_window:
            self.last_pass = "full"
            return self._full(frame)
        near = self._close_up(frame)
        if self.n % self.full_every:
            self.last_pass = "window"
            return near
        self.last_pass = "both"
        far = [d for d in self._full(frame) if all(_iou(d, n) < 0.3 for n in near)]
        return near + far


class FaceDetector:
    def __init__(self, thresh=0.6, target=None, det_size=(320, 240), window=True, max_width=None, confirm=3, new_score=0.8,
                 miss_limit=3, relock_frames=0):
        import faces
        self.faces = faces
        self.detector, self.recognizer = faces.load_models()
        self.detector.setScoreThreshold(thresh)
        self.finder = FaceFinder(self.detector, det_size, window=window, max_width=max_width,
                                 confirm=confirm, new_score=new_score, miss_limit=miss_limit,
                                 relock_frames=relock_frames)
        self.db = faces.load_db()
        self.target = target
        if target and target not in self.db:
            raise SystemExit(f"'{target}' is not enrolled. Enrolled: {', '.join(self.db) or 'nobody'}")

    def focus(self, box):
        """Call once a frame with the target you picked (or None)."""
        self.finder.focus(box)

    def detect(self, frame):
        out = []
        for box in self.finder.find(frame):
            label = f"face {box[-1]:.2f}"
            if self.db:
                who, score = self.faces.identify(self.db, self.faces.embed(self.recognizer, frame, box))
                if self.target and who != self.target:
                    continue  # only ever aim at the chosen person
                label = f"{who} {score:.2f}"
            out.append((float(box[0]), float(box[1]), float(box[2]), float(box[3]), float(box[-1]), label))
        return out
