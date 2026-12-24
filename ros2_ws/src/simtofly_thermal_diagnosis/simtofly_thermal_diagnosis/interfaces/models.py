from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple
import numpy as np

@dataclass
class ThermalFrame:
    """Temperature image. Values are always degrees Celsius."""
    temperature_c: np.ndarray
    timestamp: Optional[float] = None
    frame_id: str = "thermal_000000"
    source: str = "npy"
    metadata: Dict[str, Any] = field(default_factory=dict)
    def __post_init__(self):
        array = np.asarray(self.temperature_c, dtype=np.float32)
        if array.ndim != 2:
            raise ValueError(f"Thermal data must be 2D, got shape {array.shape}")
        if array.size == 0 or not np.isfinite(array).all():
            raise ValueError("Thermal data must be non-empty and finite")
        self.temperature_c = array

@dataclass
class Hotspot:
    hotspot_id: int
    bbox_xywh: Tuple[int, int, int, int]
    area_pixels: int
    max_temperature_c: float
    mean_temperature_c: float
    center_xy: Tuple[float, float]

@dataclass
class DiagnosisResult:
    hotspot_id: int
    severity: str
    status: str
    max_temperature_c: float
    background_temperature_c: Optional[float]
    delta_temperature_c: Optional[float]
    message: str
    metadata: Dict[str, Any] = field(default_factory=dict)

@dataclass
class FrameAnalysis:
    frame: ThermalFrame
    statistics: Dict[str, float]
    hotspots: List[Hotspot]
    diagnoses: List[DiagnosisResult]
