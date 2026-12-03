#!/usr/bin/env python3
"""Step 3: tell distinct faces apart (OpenCV YuNet detector + SFace recognizer).

Enroll each person (look at the camera, move your head a little):
  python3 vision/faces.py enroll Aaron
  python3 vision/faces.py enroll Sam
Enroll from photos instead of the camera:
  python3 vision/faces.py enroll Sam --images pic1.jpg pic2.jpg
List / remove:
  python3 vision/faces.py list
  python3 vision/faces.py forget Sam
Recognize live:
  python3 vision/faces.py recognize           # prints names, saves faces_latest.jpg
  python3 vision/faces.py recognize --show    # live window (needs monitor / VNC)
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "models")
DB_PATH = os.path.join(HERE, "faces_db.npz")
MATCH_THRESHOLD = 0.363  # SFace cosine similarity; higher = same person


def version_tuple():
    return tuple(int(x) for x in cv2.__version__.split(".")[:2])


def load_models():
    # YuNet 2023mar needs OpenCV >= 4.8; older OpenCV (Pi OS apt = 4.6) needs 2022mar
    det_name = ("face_detection_yunet_2023mar.onnx" if version_tuple() >= (4, 8)
                else "face_detection_yunet_2022mar.onnx")
    det_path = os.path.join(MODELS, det_name)
    rec_path = os.path.join(MODELS, "face_recognition_sface_2021dec.onnx")
    for p in (det_path, rec_path):
        if not os.path.isfile(p):
            sys.exit(f"Missing model: {p}")
    detector = cv2.FaceDetectorYN.create(det_path, "", (320, 320), 0.8, 0.3, 5000)
    recognizer = cv2.FaceRecognizerSF.create(rec_path, "")
    return detector, recognizer


def detect(detector, frame):
    h, w = frame.shape[:2]
    detector.setInputSize((w, h))
    _, faces = detector.detect(frame)
    return [] if faces is None else list(faces)


def embed(recognizer, frame, face):
    aligned = recognizer.alignCrop(frame, face)
    feat = recognizer.feature(aligned).flatten()
    return feat / np.linalg.norm(feat)


def load_db():
    if not os.path.isfile(DB_PATH):
        return {}
    data = np.load(DB_PATH, allow_pickle=False)
    return {k: data[k] for k in data.files}


def save_db(db):
    np.savez(DB_PATH, **db)


def biggest(faces):
    return max(faces, key=lambda f: f[2] * f[3])


def draw(frame, face, label, color):
    x, y, w, h = face[:4].astype(int)
    cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
    cv2.putText(frame, label, (x, max(15, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)


def enroll(name, samples, images, show):
    detector, recognizer = load_models()
    feats = []
    if images:
        for path in images:
            img = cv2.imread(path)
            faces = detect(detector, img) if img is not None else []
            if not faces:
                print(f"  {path}: no face found, skipped")
                continue
            feats.append(embed(recognizer, img, biggest(faces)))
            print(f"  {path}: OK")
    else:
        from camera import Camera
        cam = Camera()
        print(f"Enrolling '{name}' — look at the camera, turn your head slightly. Starting in 2s...")
        time.sleep(2)
        last = 0
        while len(feats) < samples:
            frame = cam.read()
            if frame is None:
                continue
            faces = detect(detector, frame)
            if len(faces) == 1 and time.time() - last > 0.4:
                feats.append(embed(recognizer, frame, faces[0]))
                last = time.time()
                print(f"  sample {len(feats)}/{samples}")
            elif len(faces) > 1:
                print("  more than one face in view — only the person enrolling please", end="\r")
            if show:
                for f in faces:
                    draw(frame, f, name, (255, 200, 0))
                cv2.imshow("enroll", frame)
                cv2.waitKey(1)
        cam.close()
        cv2.destroyAllWindows()

    if not feats:
        sys.exit("No face samples captured.")
    db = load_db()
    if name in db:
        feats = list(db[name]) + feats
    db[name] = np.stack(feats)
    save_db(db)
    print(f"Saved {len(db[name])} samples for '{name}'. People enrolled: {', '.join(db)}")


def identify(db, feat):
    best_name, best_score = "Unknown", -1.0
    for name, feats in db.items():
        score = float(np.max(feats @ feat))
        if score > best_score:
            best_name, best_score = name, score
    if best_score < MATCH_THRESHOLD:
        best_name = "Unknown"
    return best_name, best_score


def recognize(show, seconds):
    db = load_db()
    if not db:
        sys.exit("Nobody enrolled yet. Run: python3 vision/faces.py enroll <name>")
    detector, recognizer = load_models()
    from camera import Camera
    cam = Camera()
    print(f"Known people: {', '.join(db)}. Ctrl+C to stop.")
    last_print, last_save = "", 0
    t0 = time.time()
    try:
        while seconds <= 0 or time.time() - t0 < seconds:
            frame = cam.read()
            if frame is None:
                continue
            results = []
            for face in detect(detector, frame):
                name, score = identify(db, embed(recognizer, frame, face))
                results.append(f"{name} ({score:.2f})")
                draw(frame, face, f"{name} {score:.2f}",
                     (0, 200, 0) if name != "Unknown" else (0, 0, 255))
            line = ", ".join(results) or "no faces"
            if line != last_print:
                print(time.strftime("%H:%M:%S"), line)
                last_print = line
            if time.time() - last_save > 1:
                cv2.imwrite(os.path.join(HERE, "faces_latest.jpg"), frame)
                last_save = time.time()
            if show:
                cv2.imshow("faces (q to quit)", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    cam.close()
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("enroll")
    e.add_argument("name")
    e.add_argument("--samples", type=int, default=15)
    e.add_argument("--images", nargs="+")
    e.add_argument("--show", action="store_true")
    r = sub.add_parser("recognize")
    r.add_argument("--show", action="store_true")
    r.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = run forever)")
    sub.add_parser("list")
    f = sub.add_parser("forget")
    f.add_argument("name")
    a = ap.parse_args()

    if a.cmd == "enroll":
        enroll(a.name, a.samples, a.images, a.show)
    elif a.cmd == "recognize":
        recognize(a.show, a.seconds)
    elif a.cmd == "list":
        db = load_db()
        for n, feats in db.items():
            print(f"{n}: {len(feats)} samples")
        if not db:
            print("(nobody enrolled)")
    elif a.cmd == "forget":
        db = load_db()
        db.pop(a.name, None)
        save_db(db)
        print(f"Removed '{a.name}'.")


if __name__ == "__main__":
    main()
