"""Acquire independent RGB and TC001 streams with latest-frame buffering.

RGB and thermal capture run in separate worker threads. Readers always receive
the newest completed frame instead of waiting for the other camera or consuming
a backlog of historical frames. The two cameras are not hardware synchronized.
"""
from threading import Event, Lock, Thread
from time import monotonic
from typing import Optional, Tuple

import cv2
import numpy as np

from .tc001_capture import Tc001Capture
from .tc001_decoder import Tc001Decoder


class LiveCameraPair:
    """Manage independent RGB and TC001 capture workers."""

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

        self._lock = Lock()
        self._stop_event = Event()
        self._threads = []
        self._rgb_latest = None
        self._thermal_latest = None
        self._rgb_error = None
        self._thermal_error = None
        self._rgb_count = 0
        self._thermal_count = 0

    @property
    def is_open(self) -> bool:
        return (
            self._rgb is not None
            and self._rgb.isOpened()
            and self._thermal is not None
            and not self._stop_event.is_set()
        )

    def open(self) -> "LiveCameraPair":
        """Open both devices and start independent latest-frame workers."""
        if self.is_open:
            return self

        self.close()
        self._stop_event = Event()
        self._rgb_latest = None
        self._thermal_latest = None
        self._rgb_error = None
        self._thermal_error = None
        self._rgb_count = 0
        self._thermal_count = 0
        self._frame_index = 0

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
            # Keep the driver queue shallow; the worker continually replaces
            # its latest frame so the GUI never walks through an old backlog.
            rgb.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            # Store the RGB handle immediately so close() can release it
            # if opening the thermal device fails.
            self._rgb = rgb

            thermal = Tc001Capture(
                device=self.thermal_device,
                fps=self.fps,
                buffer_size=1,
            )
            thermal.open()
            self._thermal = thermal

            self._threads = [
                Thread(
                    target=self._capture_rgb,
                    name="simtofly-rgb-capture",
                    daemon=True,
                ),
                Thread(
                    target=self._capture_thermal,
                    name="simtofly-thermal-capture",
                    daemon=True,
                ),
            ]
            for worker in self._threads:
                worker.start()

            return self
        except Exception:
            self.close()
            raise

    def _capture_rgb(self) -> None:
        while not self._stop_event.is_set():
            try:
                ok, frame = self._rgb.read()
                captured_at = monotonic()
                if not ok or frame is None:
                    with self._lock:
                        self._rgb_error = "RGB camera did not return a frame"
                    self._stop_event.wait(0.02)
                    continue

                with self._lock:
                    self._rgb_count += 1
                    self._rgb_latest = {
                        "frame": frame,
                        "timestamp": captured_at,
                        "index": self._rgb_count,
                    }
                    self._rgb_error = None
            except Exception as exc:
                with self._lock:
                    self._rgb_error = f"{type(exc).__name__}: {exc}"
                self._stop_event.wait(0.05)

    def _capture_thermal(self) -> None:
        while not self._stop_event.is_set():
            try:
                raw_frame, captured_at = self._thermal.read()
                decoded = self._decoder.decode(
                    raw_frame,
                    frame_index=self._frame_index,
                    timestamp=captured_at,
                )
                self._frame_index += 1

                with self._lock:
                    self._thermal_count += 1
                    self._thermal_latest = {
                        "frame": decoded,
                        "timestamp": captured_at,
                        "index": self._thermal_count,
                    }
                    self._thermal_error = None
            except Exception as exc:
                with self._lock:
                    self._thermal_error = f"{type(exc).__name__}: {exc}"
                self._stop_event.wait(0.05)

    def latest_rgb(self):
        """Return latest RGB frame metadata without waiting for thermal."""
        with self._lock:
            return None if self._rgb_latest is None else dict(self._rgb_latest)

    def read_latest(self, timeout: float = 1.5) -> dict:
        """Return the newest independent RGB and thermal frames.

        The returned timestamps use time.monotonic(), allowing callers to
        calculate host-side frame age without relying on wall-clock changes.
        """
        deadline = monotonic() + max(0.0, float(timeout))

        while True:
            with self._lock:
                rgb = self._rgb_latest
                thermal = self._thermal_latest
                rgb_error = self._rgb_error
                thermal_error = self._thermal_error

            if rgb is not None and thermal is not None:
                return {
                    "rgb_bgr": rgb["frame"],
                    "rgb_timestamp": rgb["timestamp"],
                    "rgb_frame_index": rgb["index"],
                    "thermal_decoded": thermal["frame"],
                    "thermal_timestamp": thermal["timestamp"],
                    "thermal_frame_index": thermal["index"],
                }

            if self._stop_event.is_set():
                raise RuntimeError("Live camera capture has stopped")

            if monotonic() >= deadline:
                errors = []
                if rgb_error:
                    errors.append(f"RGB: {rgb_error}")
                if thermal_error:
                    errors.append(f"Thermal: {thermal_error}")
                detail = "; ".join(errors) if errors else "Waiting for first frames"
                raise TimeoutError(f"Camera frames are not ready: {detail}")

            self._stop_event.wait(0.01)

    def read(self) -> Tuple[np.ndarray, object]:
        """Backward-compatible API returning the newest RGB and decoded thermal frames."""
        latest = self.read_latest()
        return latest["rgb_bgr"], latest["thermal_decoded"]

    def close(self) -> None:
        """Stop capture workers and release both camera devices."""
        self._stop_event.set()

        rgb = self._rgb
        thermal = self._thermal

        # Release first so a blocked V4L2 read can return; then join workers.
        if rgb is not None:
            rgb.release()
        if thermal is not None:
            thermal.release()

        for worker in self._threads:
            if worker.is_alive():
                worker.join(timeout=1.0)

        self._threads = []
        self._rgb = None
        self._thermal = None

    def __enter__(self) -> "LiveCameraPair":
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
