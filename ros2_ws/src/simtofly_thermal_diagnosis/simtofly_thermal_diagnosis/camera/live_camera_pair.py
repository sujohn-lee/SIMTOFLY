"""Acquire independent RGB and TC001 thermal streams for the live GUI.

The two cameras are read sequentially. Their frames are NOT hardware synchronized
and must not be treated as pixel-aligned or simultaneous measurements.
"""
from typing import Optional, Tuple

import cv2
import numpy as np

from .tc001_capture import Tc001Capture
from .tc001_decoder import Tc001Decoder


class LiveCameraPair:
    """Manage one independent RGB camera and one TC001 thermal camera."""

    def __init__(
        self,
        rgb_device: str = "/dev/video2",
        thermal_device: str = "/dev/video0",
        rgb_width: int = 640,
        rgb_height: int = 480,
        fps: int = 15,
    ):
        self.rgb_device = rgb_device
        self.thermal_device = thermal_device
        self.rgb_width = int(rgb_width)
        self.rgb_height = int(rgb_height)
        self.fps = int(fps)
        self._rgb: Optional[cv2.VideoCapture] = None
        self._thermal: Optional[Tc001Capture] = None
        self._decoder = Tc001Decoder()
        self._frame_index = 0

    @property
    def is_open(self) -> bool:
        return (
            self._rgb is not None
            and self._rgb.isOpened()
            and self._thermal is not None
        )

    def open(self) -> "LiveCameraPair":
        """Open both devices; release both if either device fails."""
        if self.is_open:
            return self

        self.close()
        try:
            rgb = cv2.VideoCapture(self.rgb_device, cv2.CAP_V4L2)
            if not rgb.isOpened():
                rgb.release()
                raise RuntimeError(
                    f"Could not open RGB camera: {self.rgb_device}"
                )
            rgb.set(cv2.CAP_PROP_FRAME_WIDTH, self.rgb_width)
            rgb.set(cv2.CAP_PROP_FRAME_HEIGHT, self.rgb_height)
            rgb.set(cv2.CAP_PROP_FPS, self.fps)

            thermal = Tc001Capture(device=self.thermal_device, fps=self.fps)
            thermal.open()

            self._rgb = rgb
            self._thermal = thermal
            self._frame_index = 0
            return self
        except Exception:
            self.close()
            raise

    def read(self) -> Tuple[np.ndarray, object]:
        """Return RGB BGR image and decoded TC001 frame."""
        if not self.is_open:
            raise RuntimeError("Both cameras must be open before reading")

        ok, rgb_bgr = self._rgb.read()
        if not ok or rgb_bgr is None:
            raise RuntimeError(f"Failed to read RGB camera: {self.rgb_device}")

        raw_thermal, timestamp = self._thermal.read()
        decoded = self._decoder.decode(
            raw_thermal,
            frame_index=self._frame_index,
            timestamp=timestamp,
        )
        self._frame_index += 1
        return rgb_bgr, decoded

    def close(self) -> None:
        """Release both camera devices safely."""
        if self._rgb is not None:
            self._rgb.release()
            self._rgb = None
        if self._thermal is not None:
            self._thermal.release()
            self._thermal = None

