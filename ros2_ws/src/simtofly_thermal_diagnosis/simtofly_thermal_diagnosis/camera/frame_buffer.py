"""Small thread-safe latest-frame buffer with duplicate-frame accounting."""
from collections import deque
from threading import Lock
from typing import Optional

import numpy as np

from .tc001_decoder import Tc001DecodedFrame


class FrameBuffer:
    """Bounded FIFO buffer; duplicate frames are retained but counted."""

    def __init__(self, capacity: int = 4):
        if capacity < 1:
            raise ValueError("capacity must be at least 1")
        self._frames = deque(maxlen=capacity)
        self._lock = Lock()
        self.total_frames = 0
        self.duplicate_frames = 0
        self._last_raw: Optional[np.ndarray] = None

    def push(self, frame: Tc001DecodedFrame, raw_frame: np.ndarray) -> bool:
        """Append frame; return False if its raw bytes equal the previous frame."""
        raw_copy = np.ascontiguousarray(raw_frame).copy()
        with self._lock:
            is_new = self._last_raw is None or not np.array_equal(
                raw_copy, self._last_raw
            )
            self.total_frames += 1
            if not is_new:
                self.duplicate_frames += 1
            self._last_raw = raw_copy
            self._frames.append(frame)
            return is_new

    def latest(self) -> Optional[Tc001DecodedFrame]:
        with self._lock:
            return self._frames[-1] if self._frames else None

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "buffered_frames": len(self._frames),
                "total_frames": self.total_frames,
                "duplicate_frames": self.duplicate_frames,
            }
