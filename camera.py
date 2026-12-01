"""Shared camera helper: Pi Camera (ribbon cable) via Picamera2, else USB webcam via OpenCV.
Always returns BGR frames so OpenCV can use them directly.

  Camera()                       Pi camera, or USB webcam 0 if there is no Pi camera
  Camera(flip=True)              rotate 180 (camera mounted upside down)
  Camera(source="clip.mp4")      a video file instead (testing on a laptop); read() -> None at the end
"""
import cv2


class Camera:
    def __init__(self, width=640, height=480, usb_index=0, flip=False, source=None):
        self.kind = None
        self.picam = None
        self.cap = None
        self.flip = flip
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

    def read(self):
        if self.picam is not None:
            # "RGB888" in Picamera2 is actually BGR byte order -> ready for OpenCV
            frame = self.picam.capture_array()
        else:
            ok, frame = self.cap.read()
            if not ok:
                return None
        return cv2.rotate(frame, cv2.ROTATE_180) if self.flip else frame

    def close(self):
        if self.picam is not None:
            self.picam.stop()
            self.picam.close()
        if self.cap is not None:
            self.cap.release()
