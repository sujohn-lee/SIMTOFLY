"""Empirical RGB-to-thermal ROI mapping for first-stage SIMTOFLY testing.

This is a tunable 2D image-space approximation. It is not stereo calibration
and cannot compensate for arbitrary depth changes or 3D perspective effects.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple


def transform_bbox_xyxy(
    bbox_xyxy: Sequence[float],
    rgb_shape: Sequence[int],
    thermal_shape: Sequence[int],
    *,
    offset_x_px: float = 0.0,
    offset_y_px: float = 0.0,
    scale_x: float = 1.0,
    scale_y: float = 1.0,
    rotation_deg: float = 0.0,
    roi_margin_percent: float = 10.0,
) -> Optional[Tuple[int, int, int, int]]:
    """Map an RGB bounding box into thermal-image pixel coordinates.

    The mapping first normalizes for different image dimensions, then applies
    independent X/Y scale, rotation about the thermal-image center, pixel
    offsets, and an optional ROI expansion. The returned box is clipped to
    image bounds and uses (x1, y1, x2, y2) with exclusive x2/y2.
    """
    if len(bbox_xyxy) != 4 or len(rgb_shape) < 2 or len(thermal_shape) < 2:
        raise ValueError("bbox and image shapes must contain four/two values")
    rgb_h, rgb_w = int(rgb_shape[0]), int(rgb_shape[1])
    thermal_h, thermal_w = int(thermal_shape[0]), int(thermal_shape[1])
    if min(rgb_h, rgb_w, thermal_h, thermal_w) <= 0:
        raise ValueError("image dimensions must be positive")
    if scale_x <= 0 or scale_y <= 0:
        raise ValueError("scale_x and scale_y must be positive")
    if roi_margin_percent < 0:
        raise ValueError("roi_margin_percent cannot be negative")

    x1, y1, x2, y2 = (float(value) for value in bbox_xyxy)
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2)):
        raise ValueError("bbox coordinates must be finite")
    if x2 <= x1 or y2 <= y1:
        return None

    center_x = (thermal_w - 1) / 2.0
    center_y = (thermal_h - 1) / 2.0
    angle = math.radians(float(rotation_deg))
    cosine, sine = math.cos(angle), math.sin(angle)

    mapped = []
    for rgb_x, rgb_y in ((x1, y1), (x2, y1), (x2, y2), (x1, y2)):
        # Pixel-center-aware resize mapping between image dimensions.
        tx = (rgb_x + 0.5) * thermal_w / rgb_w - 0.5
        ty = (rgb_y + 0.5) * thermal_h / rgb_h - 0.5
        tx = center_x + (tx - center_x) * float(scale_x)
        ty = center_y + (ty - center_y) * float(scale_y)
        rx, ry = tx - center_x, ty - center_y
        tx = center_x + cosine * rx - sine * ry + float(offset_x_px)
        ty = center_y + sine * rx + cosine * ry + float(offset_y_px)
        mapped.append((tx, ty))

    min_x = min(point[0] for point in mapped)
    max_x = max(point[0] for point in mapped)
    min_y = min(point[1] for point in mapped)
    max_y = max(point[1] for point in mapped)

    margin_x = (max_x - min_x) * float(roi_margin_percent) / 100.0
    margin_y = (max_y - min_y) * float(roi_margin_percent) / 100.0
    out_x1 = max(0, int(math.floor(min_x - margin_x)))
    out_y1 = max(0, int(math.floor(min_y - margin_y)))
    out_x2 = min(thermal_w, int(math.ceil(max_x + margin_x)))
    out_y2 = min(thermal_h, int(math.ceil(max_y + margin_y)))

    if out_x2 <= out_x1 or out_y2 <= out_y1:
        return None
    return out_x1, out_y1, out_x2, out_y2


def detection_age_ms(source_stamp_ns: int, current_stamp_ns: int) -> float:
    """Return RGB-source detection age in milliseconds in one clock domain."""
    if source_stamp_ns <= 0 or current_stamp_ns <= 0:
        raise ValueError("timestamps must be positive")
    return (int(current_stamp_ns) - int(source_stamp_ns)) / 1_000_000.0
