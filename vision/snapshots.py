"""Annotated pictures on the SD card, to see after a flight why a target was lost.
Used by turret.py and face_follow.py (--snapshots FOLDER).
"""
import os

import cv2


class Snapshots:
    """Saves a picture a second, and one whenever the target is lost.

    Files: <folder>/run_NNN<suffix>/NNNNN_seen.jpg or _lost.jpg (the Pi's clock is unreliable, so
    numbered). A new run starts with the first picture, so a program that never got control
    leaves nothing behind. Beyond `limit` pictures the oldest runs are deleted."""

    def __init__(self, folder, limit=3000, suffix=""):
        self.folder, self.limit, self.suffix = folder, limit, suffix
        self.dir, self.n, self.last, self.seen = None, 0, 0.0, False

    @staticmethod
    def _number(run):
        digits = run[4:].split("_")[0]
        return int(digits) if digits.isdigit() else 0

    def _start(self):
        os.makedirs(self.folder, exist_ok=True)
        runs = sorted((d for d in os.listdir(self.folder) if d.startswith("run_")), key=self._number)
        nxt = self._number(runs[-1]) + 1 if runs else 1
        total = sum(len(os.listdir(os.path.join(self.folder, d))) for d in runs)
        while runs and total > self.limit:                 # free space: oldest runs first
            old = os.path.join(self.folder, runs.pop(0))
            total -= len(os.listdir(old))
            for f in os.listdir(old):
                os.remove(os.path.join(old, f))
            os.rmdir(old)
        self.dir = os.path.join(self.folder, f"run_{nxt:03d}{self.suffix}")
        os.makedirs(self.dir)
        print(f"Snapshots: {self.dir}", flush=True)

    def update(self, frame, seen, now):
        lost_now = self.seen and not seen
        self.seen = seen
        if now - self.last < (0.3 if lost_now else 1.0):
            return
        self.last = now
        try:
            if self.dir is None:
                self._start()
            self.n += 1
            cv2.imwrite(os.path.join(self.dir, f"{self.n:05d}_{'seen' if seen else 'lost'}.jpg"), frame,
                        [cv2.IMWRITE_JPEG_QUALITY, 70])
        except OSError as e:
            print(f"Snapshot not saved: {e}", flush=True)
