"""Shared camera helper: Pi Camera (ribbon cable) via Picamera2, else USB webcam via OpenCV.
Always returns BGR frames so OpenCV can use them directly.

  Camera()                       Pi camera, or USB webcam 0 if there is no Pi camera
  Camera(flip=True)              rotate 180 (camera mounted upside down)
  Camera(source="clip.mp4")      a video file instead (testing on a laptop); read() -> None at the end

If the Pi camera stops delivering frames, read() raises CameraStalled instead of waiting
forever (on the drone it stalled once ~30-60 s after boot; a fresh process gets it back).
"""
import concurrent.futures

import cv2


class CameraStalled(RuntimeError):
    """The Pi camera gave no frame within the timeout."""


def _job_result(job, timeout):
    """Wait at most `timeout` s for a Picamera2 job (raises TimeoutError)."""
    try:
        return job.get_result(timeout=timeout)   # newer Picamera2
    except TypeError:
        return job._future.result(timeout)       # Picamera2 0.3.12 (Pi OS Bookworm): no timeout argument


class Camera:
    FIRST_FRAME_TIMEOUT = 10.0   # s: the sensor needs a moment after start()
    TIMEOUT = 3.0                # s: then 30 frames missed in a row means it's stuck

    def __init__(self, width=640, height=480, usb_index=0, flip=False, source=None):
        self.kind = None
        self.picam = None
        self.cap = None
        self.flip = flip
        self.stalled = False
        self.got_frame = False
        if source is None:
            try:
                from picamera2 import Picamera2
                if Picamera2.global_camera_info():
                    self.picam = Picamera2()
                    kw = {}
                    if flip:
                        from libcamera import Transform
                        kw["transform"] = Transform(hflip=True, vflip=True)
                        self.flip = False  # done by the camera itself
                    cfg = self.picam.create_preview_configuration(
                        main={"size": (width, height), "format": "RGB888"}, **kw)
                    self.picam.configure(cfg)
                    self.picam.start()
                    self.kind = "picamera2"
            except Exception as e:
                print(f"(Picamera2 not usable: {e})")

        if self.kind is None:
            src = usb_index if source is None else source
            self.cap = cv2.VideoCapture(int(src) if str(src).isdigit() else src)
            if str(src).isdigit():
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            if not self.cap.isOpened():
                raise RuntimeError(f"Could not open camera/video: {src}")
            self.kind = f"opencv:{src}"

    def read(self, timeout=None):
        """Next BGR frame (None at the end of a video file). Raises CameraStalled if the
        Pi camera gives nothing for `timeout` s (default: TIMEOUT, FIRST_FRAME_TIMEOUT at start)."""
        if self.picam is not None:
            if timeout is None:
                timeout = self.TIMEOUT if self.got_frame else self.FIRST_FRAME_TIMEOUT
            # "RGB888" in Picamera2 is actually BGR byte order -> ready for OpenCV
            job = self.picam.capture_array(wait=False)
            try:
                frame = _job_result(job, timeout)
            except concurrent.futures.TimeoutError:
                self.stalled = True
                raise CameraStalled(f"no frame from the camera for {timeout:g} s") from None
            self.got_frame = True
        else:
            ok, frame = self.cap.read()
            if not ok:
                return None
        return cv2.rotate(frame, cv2.ROTATE_180) if self.flip else frame

    def close(self):
        if self.picam is not None and not self.stalled:   # stop() can hang on a stalled camera
            self.picam.stop()
            self.picam.close()
        if self.cap is not None:
            self.cap.release()
