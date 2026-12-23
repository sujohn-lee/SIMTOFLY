"""Freshness and source-aware safety gate for LandingGuidance."""
from dataclasses import dataclass
import math
from .target_tracker import TargetTrackStatus

_STATUS_CODES = {
    TargetTrackStatus.UNINITIALIZED.value: 0, TargetTrackStatus.TRACKING.value: 1,
    TargetTrackStatus.OUTLIER_REJECTED.value: 2, TargetTrackStatus.PREDICTED.value: 3,
    TargetTrackStatus.LOST.value: 4, TargetTrackStatus.DEGRADED.value: 5,
}

@dataclass(frozen=True)
class GuidanceSnapshot:
    valid: bool
    tracking_status: str
    measurement_stamp_ns: int
    measurement_age_sec: float
    frame_id: str
    position: tuple
    velocity: tuple
    rejection_reason: str
    measurement_source: str = "none"
    measurement_quality: float = 0.0

def status_to_code(status):
    return _STATUS_CODES.get(getattr(status, "value", str(status)), 0)

def evaluate_guidance(estimate, status, now_ns, frame_id,
                      max_age_sec=0.15, future_tolerance_sec=0.03, enabled=True):
    name = getattr(status, "value", str(status))
    stamp = int(estimate.stamp_ns) if estimate is not None else 0
    pos = tuple(float(v) for v in estimate.position) if estimate is not None else (0.0, 0.0, 0.0)
    vel = tuple(float(v) for v in estimate.velocity) if estimate is not None else (0.0, 0.0, 0.0)
    source = str(estimate.source) if estimate is not None else "none"
    quality = float(estimate.quality) if estimate is not None else 0.0
    age = (int(now_ns) - stamp) / 1e9 if stamp > 0 else -1.0
    reason = ""
    if not enabled: reason = "target_tracking_disabled"
    elif not str(frame_id).strip(): reason = "frame_id_empty"
    elif estimate is None or stamp <= 0: reason = "uninitialized"
    elif name == "DEGRADED" or source != "aruco": reason = "degraded_measurement_source:" + source
    elif name != "TRACKING": reason = "tracking_status:" + name
    elif not all(math.isfinite(v) for v in pos + vel + (quality,)): reason = "non_finite_estimate"
    elif age < -float(future_tolerance_sec): reason = "future_measurement"
    elif age > float(max_age_sec): reason = "stale_measurement"
    return GuidanceSnapshot(reason == "", name, stamp, age, str(frame_id), pos, vel,
                             reason, source, quality)
