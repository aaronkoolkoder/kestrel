"""Target detectors for turret.py. Each returns a list of targets:
    (x, y, w, h, score, label)   in full-frame pixel coordinates.

  PersonDetector  Ultralytics YOLO11n, person class only. Needs 64-bit Pi OS:
                    pip install ultralytics "numpy<2" --break-system-packages
                    yolo export model=yolo11n.pt format=ncnn imgsz=320   (much faster on a Pi)
  FaceDetector    OpenCV YuNet (models/ folder), optional SFace names. Works on 32-bit Pi OS.
"""
import os

import cv2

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


class FaceDetector:
    def __init__(self, thresh=0.6, target=None, det_size=(320, 240)):
        import faces
        self.faces = faces
        self.detector, self.recognizer = faces.load_models()
        self.detector.setScoreThreshold(thresh)
        self.detector.setInputSize(det_size)
        self.det_size = det_size
        self.db = faces.load_db()
        self.target = target
        if target and target not in self.db:
            raise SystemExit(f"'{target}' is not enrolled. Enrolled: {', '.join(self.db) or 'nobody'}")

    def detect(self, frame):
        h, w = frame.shape[:2]
        sx, sy = w / self.det_size[0], h / self.det_size[1]
        _, dets = self.detector.detect(cv2.resize(frame, self.det_size))
        out = []
        for d in ([] if dets is None else dets):
            box = d.copy()
            box[0:14:2] *= sx
            box[1:14:2] *= sy
            label = f"face {d[-1]:.2f}"
            if self.db:
                who, score = self.faces.identify(self.db, self.faces.embed(self.recognizer, frame, box))
                if self.target and who != self.target:
                    continue  # only ever aim at the chosen person
                label = f"{who} {score:.2f}"
            out.append((float(box[0]), float(box[1]), float(box[2]), float(box[3]), float(d[-1]), label))
        return out


def biggest(targets):
    """Biggest box = probably the closest person."""
    return max(targets, key=lambda t: t[2] * t[3]) if targets else None
