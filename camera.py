"""Shared camera helper: Pi Camera (ribbon cable) via Picamera2, else USB webcam via OpenCV.
Always returns BGR frames so OpenCV can use them directly."""
import cv2


class Camera:
    def __init__(self, width=640, height=480, usb_index=0):
        self.kind = None
        self.picam = None
        self.cap = None
        try:
            from picamera2 import Picamera2
            if Picamera2.global_camera_info():
                self.picam = Picamera2()
                cfg = self.picam.create_preview_configuration(
                    main={"size": (width, height), "format": "RGB888"})
                self.picam.configure(cfg)
                self.picam.start()
                self.kind = "picamera2"
        except Exception as e:
            print(f"(Picamera2 not usable: {e})")

        if self.kind is None:
            self.cap = cv2.VideoCapture(usb_index)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            if not self.cap.isOpened():
                raise RuntimeError("No camera found (no Pi camera and no USB webcam).")
            self.kind = f"usb:{usb_index}"

    def read(self):
        if self.picam is not None:
            # "RGB888" in Picamera2 is actually BGR byte order -> ready for OpenCV
            return self.picam.capture_array()
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        if self.picam is not None:
            self.picam.stop()
            self.picam.close()
        if self.cap is not None:
            self.cap.release()
