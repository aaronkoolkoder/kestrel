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
    """YuNet with a close-up window, so a tracked face can be followed about twice as far.

    YuNet needs a face about 10 px wide in the image it is given. Shrinking the whole
    640x480 frame to 320x240 (to keep it at ~48 ms on a Pi 4) halves every face, so faces
    under ~20 px (beyond ~5 m with the OV5647) are lost. While a small face is being tracked,
    this instead cuts a 320x240 window out of the FULL-resolution frame around it: same
    cost, twice the detail, so the face stays visible to ~10 px (~10 m). The whole frame is
    still checked every `full_every` frames (merged with the window), and as soon as the
    tracked face is lost for `miss_limit` frames, so new or nearer people aren't missed.

      find(frame)  -> YuNet rows (x, y, w, h, 10 landmark coords, score) in frame pixels
      focus(box)   -> tell it which face you're tracking (x, y, w, h) or None; once a frame
    """

    def __init__(self, detector, det_size=(320, 240), window=True, max_face=0.2, full_every=5, miss_limit=3):
        self.det, self.det_size = detector, det_size
        self.window, self.max_face = window, max_face
        self.full_every, self.miss_limit = full_every, miss_limit
        self.tracked = None       # (cx, cy, w) of the face being followed, frame pixels
        self.misses = 0
        self.n = 0
        self.last_pass = "full"   # "full", "window" or "both" (for the status line)

    def focus(self, box):
        if box is None:
            self.misses += 1
            if self.misses >= self.miss_limit:
                self.tracked = None
        else:
            x, y, w, h = (float(v) for v in box[:4])
            self.tracked, self.misses = (x + w / 2, y + h / 2, w), 0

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

    def _close_up(self, frame):
        h, w = frame.shape[:2]
        dw, dh = min(self.det_size[0], w), min(self.det_size[1], h)
        cx, cy, _ = self.tracked
        x0 = int(min(max(cx - dw / 2, 0), w - dw))
        y0 = int(min(max(cy - dh / 2, 0), h - dh))
        return self._run(np.ascontiguousarray(frame[y0:y0 + dh, x0:x0 + dw]), 1.0, 1.0, x0, y0)

    def find(self, frame):
        self.n += 1
        w = frame.shape[1]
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
    def __init__(self, thresh=0.6, target=None, det_size=(320, 240), window=True):
        import faces
        self.faces = faces
        self.detector, self.recognizer = faces.load_models()
        self.detector.setScoreThreshold(thresh)
        self.finder = FaceFinder(self.detector, det_size, window=window)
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
