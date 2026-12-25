from .detection.hotspot_detector import HotspotDetector
from .diagnosis.anomaly_analyzer import AnomalyAnalyzer
from .interfaces.models import FrameAnalysis
from .processing.temperature_analyzer import analyze_temperature

class ThermalDiagnosisPipeline:
    def __init__(self,hotspot_threshold_c=28.0,min_area_pixels=4,
                 warning_delta_c=5.0,critical_delta_c=10.0,margin_pixels=15):
        self.hotspot_detector=HotspotDetector(hotspot_threshold_c,min_area_pixels)
        self.anomaly_analyzer=AnomalyAnalyzer(
            warning_delta_c,critical_delta_c,margin_pixels)

    def process(self,thermal_frame):
        stats=analyze_temperature(thermal_frame.temperature_c)
        hotspots=self.hotspot_detector.detect(thermal_frame.temperature_c)
        diagnoses=self.anomaly_analyzer.analyze(thermal_frame.temperature_c,hotspots)
        return FrameAnalysis(thermal_frame,stats,hotspots,diagnoses)
