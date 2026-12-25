import cv2
import numpy as np
from ..interfaces.models import Hotspot

class HotspotDetector:
    """Detect connected thermal regions above an absolute Celsius threshold."""
    def __init__(self, threshold_c=28.0, min_area_pixels=4, connectivity=8):
        if min_area_pixels < 1 or connectivity not in (4, 8):
            raise ValueError("min_area_pixels must be positive and connectivity 4 or 8")
        self.threshold_c = float(threshold_c)
        self.min_area_pixels = int(min_area_pixels)
        self.connectivity = int(connectivity)

    def detect(self, temperature_c):
        data = np.asarray(temperature_c, dtype=np.float32)
        if data.ndim != 2 or not np.isfinite(data).all():
            raise ValueError("Expected a finite 2D temperature matrix")
        mask = (data >= self.threshold_c).astype(np.uint8)
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(
            mask, connectivity=self.connectivity)
        found = []
        for label in range(1, count):
            x, y, width, height, area = [int(v) for v in stats[label]]
            if area < self.min_area_pixels:
                continue
            region = data[labels == label]
            cx, cy = centroids[label]
            found.append(Hotspot(len(found)+1, (x,y,width,height), area,
                                 float(np.max(region)), float(np.mean(region)),
                                 (float(cx), float(cy))))
        return found
