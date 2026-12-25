"""Decode the tested TC001 640x1024 composite YUYV frame.

The first 640x512 section is retained as a YUYV visible-image candidate.
The second 640x512 section is interpreted as little-endian uint16 radiometry.
The radiometric conversion follows the user's validated offline extractor:
    temperature_c = raw_uint16 / 64.0 - 273.15
"""
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from ..interfaces.models import ThermalFrame


@dataclass
class Tc001DecodedFrame:
    """One decoded composite camera frame."""

    thermal_frame: ThermalFrame
    visible_bgr: np.ndarray
    thermal_raw: np.ndarray
    frame_index: int
    timestamp: float


class Tc001Decoder:
    """Decode raw TC001 YUYV bytes without converting radiometry through RGB."""

    WIDTH = 640
    SECTION_HEIGHT = 512
    COMPOSITE_HEIGHT = SECTION_HEIGHT * 2
    BYTES_PER_PIXEL = 2
    FRAME_BYTES = WIDTH * COMPOSITE_HEIGHT * BYTES_PER_PIXEL

    def decode(
        self,
        raw_frame: np.ndarray,
        frame_index: int = 0,
        timestamp: Optional[float] = None,
    ) -> Tc001DecodedFrame:
        """Decode one raw frame supplied as bytes or an HxWx2 uint8 array."""
        raw = np.asarray(raw_frame)
        if raw.dtype != np.uint8:
            raise ValueError(f"TC001 raw frame must be uint8, got {raw.dtype}")

        if raw.ndim == 1:
            if raw.size != self.FRAME_BYTES:
                raise ValueError(
                    f"Expected {self.FRAME_BYTES} bytes, received {raw.size}"
                )
            raw = raw.reshape(self.COMPOSITE_HEIGHT, self.WIDTH, 2)
        elif raw.shape != (self.COMPOSITE_HEIGHT, self.WIDTH, 2):
            raise ValueError(
                "Expected raw YUYV frame shape "
                f"({self.COMPOSITE_HEIGHT}, {self.WIDTH}, 2), got {raw.shape}. "
                "OpenCV may be converting the camera stream; raw YUYV access is required."
            )

        # Keep the first section in YUYV format; convert only for display.
        visible_yuyv = np.ascontiguousarray(raw[: self.SECTION_HEIGHT])
        visible_bgr = cv2.cvtColor(visible_yuyv, cv2.COLOR_YUV2BGR_YUY2)

        # Preserve the second section's original bytes before uint16 decoding.
        thermal_bytes = np.ascontiguousarray(raw[self.SECTION_HEIGHT :]).reshape(-1)
        thermal_raw = thermal_bytes.view("<u2").reshape(
            self.SECTION_HEIGHT, self.WIDTH
        )
        temperature_c = thermal_raw.astype(np.float32) / 64.0 - 273.15

        if not np.isfinite(temperature_c).all():
            raise ValueError("Decoded temperature frame contains non-finite values")

        stamp = float(timestamp) if timestamp is not None else 0.0
        thermal_frame = ThermalFrame(
            temperature_c=temperature_c,
            timestamp=stamp,
            frame_id=f"tc001_{frame_index:08d}",
            source="tc001_v4l2",
            metadata={
                "device_format": "YUYV",
                "composite_width": self.WIDTH,
                "composite_height": self.COMPOSITE_HEIGHT,
                "section_height": self.SECTION_HEIGHT,
                "radiometry_encoding": "little-endian uint16, Kelvin x 64",
                "conversion": "raw_uint16 / 64.0 - 273.15",
            },
        )
        return Tc001DecodedFrame(
            thermal_frame=thermal_frame,
            visible_bgr=visible_bgr,
            thermal_raw=thermal_raw.copy(),
            frame_index=int(frame_index),
            timestamp=stamp,
        )
