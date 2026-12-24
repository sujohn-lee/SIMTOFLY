"""OpenCV/V4L2 raw-frame capture for the TC001 composite stream."""
import time
from typing import Optional

import cv2
import numpy as np

from .tc001_decoder import Tc001Decoder


class Tc001Capture:
    """Capture unconverted 640x1024 YUYV frames from a V4L2 device.

    CAP_PROP_CONVERT_RGB is disabled deliberately. If the backend cannot return
    raw HxWx2 YUYV data, read() raises instead of silently corrupting radiometry.
    """

    def __init__(
        self,
        device: str = "/dev/video0",
        width: int = 640,
        height: int = 1024,
        fps: int = 15,
        buffer_size: int = 4,
    ):
        if width != Tc001Decoder.WIDTH or height != Tc001Decoder.COMPOSITE_HEIGHT:
            raise ValueError("This TC001 decoder currently requires 640x1024 frames")
        self.device = device
        self.width = width
        self.height = height
        self.fps = fps
        self.buffer_size = buffer_size
        self._capture: Optional[cv2.VideoCapture] = None

    def open(self) -> "Tc001Capture":
        if self._capture is not None and self._capture.isOpened():
            return self
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            raise RuntimeError(f"Could not open TC001 camera: {self.device}")

        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, self.buffer_size)
        # Critical: retain packed YUYV bytes; do not ask OpenCV for BGR.
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)

        actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if (actual_width, actual_height) != (self.width, self.height):
            cap.release()
            raise RuntimeError(
                f"Camera negotiated {actual_width}x{actual_height}; "
                f"expected {self.width}x{self.height}"
            )
        self._capture = cap
        return self

    def read(self) -> tuple[np.ndarray, float]:
        """Return one raw HxWx2 uint8 frame and its host monotonic timestamp."""
        if self._capture is None or not self._capture.isOpened():
            raise RuntimeError("Camera is not open; call open() first")
        ok, frame = self._capture.read()
        timestamp = time.monotonic()
        if not ok or frame is None:
            raise RuntimeError("Failed to read a frame from the TC001 camera")
        if frame.dtype != np.uint8 or frame.shape != (self.height, self.width, 2):
            raise RuntimeError(
                "OpenCV did not return raw YUYV bytes. "
                f"Received dtype={frame.dtype}, shape={frame.shape}; expected "
                f"uint8 ({self.height}, {self.width}, 2). "
                "Do not continue with temperature decoding until raw capture "
                "is available from this OpenCV/V4L2 build."
            )
        return frame, timestamp

    def release(self) -> None:
        if self._capture is not None:
            self._capture.release()
            self._capture = None

    def __enter__(self) -> "Tc001Capture":
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.release()
