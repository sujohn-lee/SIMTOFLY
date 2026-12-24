import numpy as np
import pytest
from simtofly_thermal_diagnosis.interfaces.models import ThermalFrame
from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline

def test_frame_rejects_non_2d():
    with pytest.raises(ValueError):
        ThermalFrame(np.zeros((8,8,3),dtype=np.float32))

def test_frame_rejects_non_finite_values():
    values=np.ones((8,8),dtype=np.float32); values[0,0]=np.nan
    with pytest.raises(ValueError):
        ThermalFrame(values)

def test_pipeline_detects_hot_region_and_classifies():
    values=np.full((64,64),24.0,dtype=np.float32)
    values[25:32,25:32]=36.0
    result=ThermalDiagnosisPipeline(
        hotspot_threshold_c=28.0,min_area_pixels=4,
        warning_delta_c=5.0,critical_delta_c=10.0).process(ThermalFrame(values))
    assert len(result.hotspots)==1
    assert result.hotspots[0].area_pixels==49
    assert result.diagnoses[0].severity=="CRITICAL"
    assert result.statistics["max_c"]==pytest.approx(36.0)

def test_pipeline_no_hotspot():
    result=ThermalDiagnosisPipeline().process(
        ThermalFrame(np.full((32,32),23.0,dtype=np.float32)))
    assert result.hotspots==[] and result.diagnoses==[]
