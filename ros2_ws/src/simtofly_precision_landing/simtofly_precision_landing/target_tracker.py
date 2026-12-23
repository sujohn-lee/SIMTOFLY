"""Timestamp-aware alpha-beta tracker with explicit measurement provenance."""
from dataclasses import dataclass
from enum import Enum
import math
import numpy as np


class TargetTrackStatus(str, Enum):
    UNINITIALIZED = "UNINITIALIZED"
    TRACKING = "TRACKING"
    DEGRADED = "DEGRADED"
    OUTLIER_REJECTED = "OUTLIER_REJECTED"
    PREDICTED = "PREDICTED"
    LOST = "LOST"


@dataclass(frozen=True)
class TargetTrackEstimate:
    stamp_ns: int
    position: tuple
    velocity: tuple
    status: TargetTrackStatus
    innovation_m: float
    measurement_accepted: bool
    source: str = "aruco"
    quality: float = 1.0


class TargetTracker:
    """Constant-velocity filter; flow can update but never initialize 3-D state."""
    def __init__(self, alpha=0.65, beta=0.12, max_innovation_m=1.0,
                 max_track_gap_sec=0.50, loss_timeout_sec=0.35,
                 flow_alpha_scale=0.25, flow_beta_scale=0.20):
        if not 0 < alpha <= 1 or not 0 <= beta <= 1:
            raise ValueError("invalid alpha/beta")
        if min(max_innovation_m, max_track_gap_sec, loss_timeout_sec) <= 0:
            raise ValueError("tracker limits must be positive")
        self.alpha, self.beta = float(alpha), float(beta)
        self.max_innovation_m = float(max_innovation_m)
        self.max_track_gap_ns = int(max_track_gap_sec * 1e9)
        self.loss_timeout_ns = int(loss_timeout_sec * 1e9)
        self.flow_alpha_scale, self.flow_beta_scale = float(flow_alpha_scale), float(flow_beta_scale)
        self.reset()

    def reset(self):
        self._position = None
        self._velocity = np.zeros(3, dtype=np.float64)
        self._stamp_ns = None
        self._status = TargetTrackStatus.UNINITIALIZED
        self._last_innovation = 0.0
        self._source, self._quality = "none", 0.0

    @property
    def status(self):
        return self._status

    @property
    def last_stamp_ns(self):
        return self._stamp_ns

    def _initialize(self, measurement, stamp_ns, source, quality):
        self._position = measurement.copy()
        self._velocity[:] = 0.0
        self._stamp_ns = stamp_ns
        self._source, self._quality = source, quality
        self._status = TargetTrackStatus.TRACKING
        self._last_innovation = 0.0

    def update(self, position, stamp_ns, source="aruco", quality=1.0):
        stamp_ns = int(stamp_ns)
        source = str(getattr(source, "value", source)).lower()
        quality = float(quality)
        measurement = np.asarray(position, dtype=np.float64).reshape(3)
        if source not in ("aruco", "optical_flow") or not math.isfinite(quality) or not 0 <= quality <= 1:
            return None
        if not np.all(np.isfinite(measurement)) or stamp_ns <= 0 or stamp_ns <= (self._stamp_ns or 0):
            return None
        if self._position is None:
            if source != "aruco":
                return None
            self._initialize(measurement, stamp_ns, source, quality)
            return self._estimate(stamp_ns, 0.0, True)

        dt_ns = stamp_ns - self._stamp_ns
        if dt_ns > min(self.max_track_gap_ns, self.loss_timeout_ns):
            if source != "aruco":
                self._status = TargetTrackStatus.LOST
                return self._estimate(self._stamp_ns, self._last_innovation, False)
            self._initialize(measurement, stamp_ns, source, quality)
            return self._estimate(stamp_ns, 0.0, True)

        dt = dt_ns / 1e9
        predicted = self._position + self._velocity * dt
        residual = measurement - predicted
        innovation = float(np.linalg.norm(residual))
        self._last_innovation = innovation
        limit = self.max_innovation_m * (0.65 if source == "optical_flow" else 1.0)
        if not math.isfinite(innovation) or innovation > limit:
            self._status = TargetTrackStatus.OUTLIER_REJECTED
            return self._estimate(self._stamp_ns, innovation, False)

        flow = source == "optical_flow"
        a = self.alpha * (self.flow_alpha_scale if flow else 1.0)
        b = self.beta * (self.flow_beta_scale if flow else 1.0)
        self._position = predicted + a * residual
        self._velocity = self._velocity + (b / dt) * residual
        self._stamp_ns, self._source, self._quality = stamp_ns, source, quality
        self._status = TargetTrackStatus.DEGRADED if flow else TargetTrackStatus.TRACKING
        return self._estimate(stamp_ns, innovation, True)

    def check_timeout(self, now_ns):
        if self._position is None:
            self._status = TargetTrackStatus.UNINITIALIZED
        elif int(now_ns) - self._stamp_ns > self.loss_timeout_ns:
            self._status = TargetTrackStatus.LOST
        return self._estimate(self._stamp_ns, self._last_innovation, False) if self._position is not None else None

    def _estimate(self, stamp_ns, innovation, accepted):
        return TargetTrackEstimate(int(stamp_ns), tuple(map(float, self._position)),
            tuple(map(float, self._velocity)), self._status, float(innovation),
            bool(accepted), self._source, self._quality)
