import numpy as np

def analyze_temperature(temperature_c):
    data = np.asarray(temperature_c, dtype=np.float32)
    if data.ndim != 2 or data.size == 0 or not np.isfinite(data).all():
        raise ValueError("Expected a non-empty finite 2D temperature matrix")
    max_y, max_x = np.unravel_index(int(np.argmax(data)), data.shape)
    return {
        "min_c": float(np.min(data)), "max_c": float(np.max(data)),
        "mean_c": float(np.mean(data)), "median_c": float(np.median(data)),
        "std_c": float(np.std(data)),
        "max_location_xy": [int(max_x), int(max_y)],
        "width": int(data.shape[1]), "height": int(data.shape[0]),
    }
