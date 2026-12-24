"""Launch with: streamlit run this_file.py."""
from io import BytesIO
from pathlib import Path
import sys
import tempfile
import numpy as np
import streamlit as st

# Make direct "streamlit run path/to/streamlit_app.py" execution import-safe.
PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from simtofly_thermal_diagnosis.detection.yolo_detector import YOLODetector
from simtofly_thermal_diagnosis.interfaces.models import ThermalFrame
from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline
from simtofly_thermal_diagnosis.processing.visualizer import render_thermal
from simtofly_thermal_diagnosis.reporting.report_writer import write_report

def main():
    st.set_page_config(page_title="SIMTOFLY Thermal Diagnosis",layout="wide")
    st.title("SIMTOFLY | Power-Line Thermal Diagnosis")
    st.caption("v1.0.0 · Independent thermal analysis and optional RGB YOLO")
    with st.sidebar:
        st.header("Thermal settings")
        threshold=st.number_input("Hotspot threshold (°C)",value=28.0,step=0.5)
        min_area=st.number_input("Minimum hotspot area (pixels)",min_value=1,value=4,step=1)
        warning=st.number_input("Warning delta (°C)",value=5.0,step=0.5)
        critical=st.number_input("Critical delta (°C)",value=10.0,step=0.5)
        st.divider()
        st.header("Optional RGB YOLO")
        weights=st.file_uploader("Upload YOLO .pt weights",type=["pt"])
        confidence=st.slider("YOLO confidence",0.05,0.95,0.50,0.05)
        rgb_file=st.file_uploader("Upload RGB image",type=["png","jpg","jpeg"])
    thermal_file=st.file_uploader("Upload temperature matrix (.npy, Celsius)",type=["npy"])
    if thermal_file is None:
        st.info("Upload a 2D temperature_frame.npy file to begin.")
        st.write("Input must contain Celsius values, not raw YUYV bytes. RGB/thermal synchronization and geometric fusion are deferred.")
        return
    try:
        values=np.load(BytesIO(thermal_file.getvalue()),allow_pickle=False)
        frame=ThermalFrame(values,source=thermal_file.name,metadata={"unit":"degC"})
        pipeline=ThermalDiagnosisPipeline(
            hotspot_threshold_c=float(threshold),min_area_pixels=int(min_area),
            warning_delta_c=float(warning),critical_delta_c=float(critical))
        analysis=pipeline.process(frame)
    except Exception as exc:
        st.error(f"Thermal processing failed: {type(exc).__name__}: {exc}")
        return
    left,right=st.columns(2)
    with left:
        st.subheader("Thermal image")
        st.image(render_thermal(frame.temperature_c,analysis.hotspots),use_container_width=True)
    with right:
        st.subheader("Temperature statistics")
        a,b,c=st.columns(3)
        a.metric("Maximum",f"{analysis.statistics['max_c']:.2f} °C")
        b.metric("Mean",f"{analysis.statistics['mean_c']:.2f} °C")
        c.metric("Minimum",f"{analysis.statistics['min_c']:.2f} °C")
        st.write(f"Resolution: {analysis.statistics['width']} × {analysis.statistics['height']}")
        st.write(f"Detected hotspots: {len(analysis.hotspots)}")
    st.subheader("Hotspot diagnosis")
    if not analysis.diagnoses:
        st.success("No hotspot exceeded the configured absolute temperature threshold.")
    else:
        rows=[]
        for hot,diag in zip(analysis.hotspots,analysis.diagnoses):
            rows.append({"ID":hot.hotspot_id,"Severity":diag.severity,
                "Area (px)":hot.area_pixels,"Max (°C)":round(diag.max_temperature_c,2),
                "Background (°C)":None if diag.background_temperature_c is None else round(diag.background_temperature_c,2),
                "Delta (°C)":None if diag.delta_temperature_c is None else round(diag.delta_temperature_c,2),
                "Message":diag.message})
        st.dataframe(rows,use_container_width=True,hide_index=True)
    if rgb_file is not None and weights is not None:
        st.subheader("Independent RGB object detection")
        try:
            import cv2
            from PIL import Image
            rgb=np.asarray(Image.open(rgb_file).convert("RGB"))
            bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
            with tempfile.NamedTemporaryFile(suffix=".pt",delete=False) as temp:
                temp.write(weights.getvalue())
                weight_path=temp.name
            try:
                detector=YOLODetector(weight_path,confidence=float(confidence))
                annotated,detections=detector.detect(bgr)
                st.image(annotated,caption="RGB detections; not geometrically fused with thermal image",use_container_width=True)
                st.json(detections)
            finally:
                Path(weight_path).unlink(missing_ok=True)
        except Exception as exc:
            st.error(f"YOLO inference failed: {type(exc).__name__}: {exc}")
    elif (rgb_file is None)!=(weights is None):
        st.info("Upload both an RGB image and a .pt model to run RGB detection.")
    st.caption("WARNING: 5 °C / 10 °C delta values are development thresholds, not validated electrical safety criteria.")
    if st.button("Prepare downloadable report"):
        with tempfile.TemporaryDirectory() as directory:
            paths=write_report(analysis,directory)
            image=render_thermal(frame.temperature_c,analysis.hotspots)
            import cv2
            image_path=Path(directory)/"thermal_heatmap.png"
            cv2.imwrite(str(image_path),cv2.cvtColor(image,cv2.COLOR_RGB2BGR))
            st.download_button("Download JSON report",Path(paths["json"]).read_bytes(),
                file_name="thermal_diagnosis_report.json",mime="application/json")
            st.download_button("Download CSV report",Path(paths["csv"]).read_bytes(),
                file_name="thermal_diagnosis_report.csv",mime="text/csv")
            st.download_button("Download heatmap PNG",image_path.read_bytes(),
                file_name="thermal_heatmap.png",mime="image/png")

if __name__=="__main__":
    main()
