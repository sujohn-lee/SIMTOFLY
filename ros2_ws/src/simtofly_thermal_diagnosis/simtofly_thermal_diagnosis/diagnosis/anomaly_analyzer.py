import numpy as np
from ..interfaces.models import DiagnosisResult

class AnomalyAnalyzer:
    """Compare each hotspot with a local ring. Thresholds are demo values, not safety limits."""
    def __init__(self, warning_delta_c=5.0, critical_delta_c=10.0, margin_pixels=15):
        if critical_delta_c <= warning_delta_c:
            raise ValueError("critical_delta_c must exceed warning_delta_c")
        self.warning_delta_c = float(warning_delta_c)
        self.critical_delta_c = float(critical_delta_c)
        self.margin_pixels = int(margin_pixels)

    def analyze(self, temperature_c, hotspots):
        data = np.asarray(temperature_c, dtype=np.float32)
        if data.ndim != 2 or not np.isfinite(data).all():
            raise ValueError("Expected a finite 2D temperature matrix")
        all_hot = np.zeros(data.shape, dtype=bool)
        for item in hotspots:
            x,y,w,h = item.bbox_xywh
            all_hot[max(0,y):min(data.shape[0],y+h),
                    max(0,x):min(data.shape[1],x+w)] = True
        results = []
        for item in hotspots:
            x,y,w,h = item.bbox_xywh
            x0,y0 = max(0,x-self.margin_pixels), max(0,y-self.margin_pixels)
            x1,y1 = min(data.shape[1],x+w+self.margin_pixels), min(data.shape[0],y+h+self.margin_pixels)
            ring_mask = np.ones((y1-y0,x1-x0), dtype=bool)
            ring_mask[y-y0:y-y0+h, x-x0:x-x0+w] = False
            ring_mask &= ~all_hot[y0:y1,x0:x1]
            ring = data[y0:y1,x0:x1][ring_mask]
            background = (float(np.median(ring)) if ring.size >= 10 else
                          (float(np.median(data[~all_hot])) if np.any(~all_hot) else None))
            if background is None:
                delta, severity, status = None, "UNKNOWN", "INSUFFICIENT_BACKGROUND"
                message = "주변 배경 온도를 계산할 수 없습니다."
            else:
                delta = float(item.max_temperature_c-background)
                if delta >= self.critical_delta_c:
                    severity,status,message = "CRITICAL","ANOMALY","주변 배경 대비 온도 상승이 매우 큽니다."
                elif delta >= self.warning_delta_c:
                    severity,status,message = "WARNING","ANOMALY","주변 배경 대비 온도 상승이 감지되었습니다."
                else:
                    severity,status,message = "NORMAL","NO_DELTA_ANOMALY","설정된 온도차 기준 미만입니다."
            results.append(DiagnosisResult(
                item.hotspot_id,severity,status,float(item.max_temperature_c),
                background,delta,message,
                {"bbox_xywh":list(item.bbox_xywh),"area_pixels":int(item.area_pixels)}))
        return results
