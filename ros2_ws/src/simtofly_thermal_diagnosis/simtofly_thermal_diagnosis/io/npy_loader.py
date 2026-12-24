from pathlib import Path
import numpy as np
from ..interfaces.models import ThermalFrame

def load_temperature_npy(path, timestamp=None, frame_id="thermal_000000"):
    """Load a 2D temperature matrix in Celsius from a NumPy file."""
    source = Path(path).expanduser()
    if not source.is_file():
        raise FileNotFoundError(f"Thermal NPY file not found: {source}")
    array = np.load(str(source), allow_pickle=False)
    return ThermalFrame(array, timestamp, frame_id, str(source.resolve()),
                        {"path": str(source.resolve()), "unit": "degC"})

def load_temperature_array(array, source="memory", timestamp=None, frame_id="thermal_000000"):
    return ThermalFrame(array, timestamp, frame_id, source, {"unit": "degC"})
