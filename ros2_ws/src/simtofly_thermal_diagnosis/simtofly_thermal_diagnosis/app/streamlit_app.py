"""Streamlit dashboard for live RGB/thermal cameras and offline analysis."""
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

from simtofly_thermal_diagnosis.camera.live_camera_pair import LiveCameraPair
from simtofly_thermal_diagnosis.detection.yolo_detector import YOLODetector
from simtofly_thermal_diagnosis.interfaces.models import ThermalFrame
from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline
from simtofly_thermal_diagnosis.processing.visualizer import render_thermal
from simtofly_thermal_diagnosis.reporting.report_writer import write_report


def _build_pipeline(threshold, min_area, warning, critical):
    return ThermalDiagnosisPipeline(
        hotspot_threshold_c=float(threshold),
        min_area_pixels=int(min_area),
        warning_delta_c=float(warning),
        critical_delta_c=float(critical),
    )


def _render_live_thermal(temperature_c, hotspots):
    """Create a fast OpenCV thermal preview with hotspot boxes."""
    import cv2

    values = np.asarray(temperature_c, dtype=np.float32)
    normalized = cv2.normalize(values, None, 0, 255, cv2.NORM_MINMAX)
    colored_bgr = cv2.applyColorMap(normalized.astype(np.uint8), cv2.COLORMAP_INFERNO)
    for hotspot in hotspots:
        x, y, width, height = hotspot.bbox_xywh
        cv2.rectangle(
            colored_bgr,
            (int(x), int(y)),
            (int(x + width), int(y + height)),
            (255, 255, 0),
            2,
        )
        cv2.putText(
            colored_bgr,
            f"HS{hotspot.hotspot_id}",
            (int(x), max(18, int(y) - 5)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 0),
            1,
            cv2.LINE_AA,
        )
    return cv2.cvtColor(colored_bgr, cv2.COLOR_BGR2RGB)


def _show_live_mode(threshold, min_area, warning, critical):
    st.subheader("Live camera monitoring")
    st.caption(
        "RGB camera: independent camera device · Thermal camera: TC001. "
        "The streams are not hardware-synchronized or geometrically registered."
    )

    with st.sidebar:
        st.divider()
        st.header("Live camera devices")
        # rgb_device = st.text_input("RGB camera device", value="/dev/video2")
        # thermal_device = st.text_input("TC001 thermal device", value="/dev/video0")
        rgb_device = st.text_input(
                "RGB camera device",
                value=(
                    "/dev/v4l/by-id/"
                    "usb-Alpha_Imaging_Tech._Corp._WN_Camera-video-index0"
                ),
                key="rgb_camera_device_persistent",
            )

        thermal_device = st.text_input(
            "TC001 thermal device",
            value=(
                "/dev/v4l/by-id/"
                "usb-Generic_USB_Camera_200901010001-video-index0"
            ),
            key="tc001_camera_device_persistent",
        )
        camera_fps = st.selectbox("Requested camera FPS", [5, 10, 15, 20, 25, 30], index=2)

    if "live_camera_pair" not in st.session_state:
        st.session_state.live_camera_pair = None
    if "live_camera_error" not in st.session_state:
        st.session_state.live_camera_error = None

    start_col, stop_col, status_col = st.columns([1, 1, 2])
    with start_col:
        start_clicked = st.button(
            "Start cameras",
            type="primary",
            use_container_width=True,
            disabled=st.session_state.live_camera_pair is not None,
        )
    with stop_col:
        stop_clicked = st.button(
            "Stop cameras",
            use_container_width=True,
            disabled=st.session_state.live_camera_pair is None,
        )

    if start_clicked:
        pair = LiveCameraPair(
            rgb_device=rgb_device,
            thermal_device=thermal_device,
            fps=int(camera_fps),
        )
        try:
            pair.open()
            st.session_state.live_camera_pair = pair
            st.session_state.live_camera_error = None
        except Exception as exc:
            pair.close()
            st.session_state.live_camera_pair = None
            st.session_state.live_camera_error = (
                f"{type(exc).__name__}: {exc}"
            )

    if stop_clicked:
        pair = st.session_state.live_camera_pair
        if pair is not None:
            pair.close()
        st.session_state.live_camera_pair = None

    if st.session_state.live_camera_error:
        st.error(st.session_state.live_camera_error)

    pair = st.session_state.live_camera_pair
    if pair is None:
        st.info(
            "Select the camera devices in the sidebar, then click **Start cameras**. "
            "Default devices: RGB /dev/video2 and TC001 /dev/video0."
        )
        return

    if not hasattr(st, "fragment"):
        st.error(
            "Live refresh requires Streamlit 1.37 or newer. Upgrade with: "
            "python3 -m pip install --user --upgrade streamlit"
        )
        return

    pipeline = _build_pipeline(threshold, min_area, warning, critical)

    @st.fragment(run_every="150ms")
    def live_frame_panel():
        active_pair = st.session_state.live_camera_pair
        if active_pair is None:
            st.info("Camera stopped.")
            return
        try:
            rgb_bgr, decoded = active_pair.read()
            thermal_frame = decoded.thermal_frame
            analysis = pipeline.process(thermal_frame)

            rgb_rgb = __import__("cv2").cvtColor(rgb_bgr, __import__("cv2").COLOR_BGR2RGB)
            thermal_rgb = _render_live_thermal(
                thermal_frame.temperature_c, analysis.hotspots
            )

            rgb_col, thermal_col = st.columns(2)
            with rgb_col:
                st.markdown("**Independent RGB camera**")
                st.image(rgb_rgb, channels="RGB", use_container_width=True)
                st.caption(
                    f"{rgb_bgr.shape[1]} × {rgb_bgr.shape[0]} · {rgb_device}"
                )
            with thermal_col:
                st.markdown("**TC001 thermal camera**")
                st.image(thermal_rgb, channels="RGB", use_container_width=True)
                st.caption(
                    f"{thermal_frame.temperature_c.shape[1]} × "
                    f"{thermal_frame.temperature_c.shape[0]} · {thermal_device}"
                )

            stat_cols = st.columns(4)
            stat_cols[0].metric(
                "Maximum", f"{analysis.statistics['max_c']:.2f} °C"
            )
            stat_cols[1].metric(
                "Mean", f"{analysis.statistics['mean_c']:.2f} °C"
            )
            stat_cols[2].metric(
                "Minimum", f"{analysis.statistics['min_c']:.2f} °C"
            )
            stat_cols[3].metric("Hotspots", str(len(analysis.hotspots)))

            if not analysis.diagnoses:
                st.success("No hotspot exceeded the configured threshold.")
            else:
                rows = []
                for hot, diagnosis in zip(analysis.hotspots, analysis.diagnoses):
                    rows.append({
                        "ID": hot.hotspot_id,
                        "Severity": diagnosis.severity,
                        "Area (px)": hot.area_pixels,
                        "Max (°C)": round(diagnosis.max_temperature_c, 2),
                        "Background (°C)": (
                            None if diagnosis.background_temperature_c is None
                            else round(diagnosis.background_temperature_c, 2)
                        ),
                        "Delta (°C)": (
                            None if diagnosis.delta_temperature_c is None
                            else round(diagnosis.delta_temperature_c, 2)
                        ),
                        "Message": diagnosis.message,
                    })
                st.dataframe(rows, use_container_width=True, hide_index=True)

        except Exception as exc:
            st.error(f"Live camera/analysis error: {type(exc).__name__}: {exc}")
            active_pair.close()
            st.session_state.live_camera_pair = None

    live_frame_panel()


def _show_upload_mode(threshold, min_area, warning, critical):
    thermal_file = st.file_uploader(
        "Upload temperature matrix (.npy, Celsius)", type=["npy"]
    )
    if thermal_file is None:
        st.info("Upload a 2D temperature_frame.npy file to begin.")
        st.write(
            "Input must contain Celsius values, not raw YUYV bytes. "
            "RGB/thermal synchronization and geometric fusion are deferred."
        )
        return

    try:
        values = np.load(BytesIO(thermal_file.getvalue()), allow_pickle=False)
        frame = ThermalFrame(
            values,
            source=thermal_file.name,
            metadata={"unit": "degC"},
        )
        pipeline = _build_pipeline(threshold, min_area, warning, critical)
        analysis = pipeline.process(frame)
    except Exception as exc:
        st.error(f"Thermal processing failed: {type(exc).__name__}: {exc}")
        return

    left, right = st.columns(2)
    with left:
        st.subheader("Thermal image")
        st.image(
            render_thermal(frame.temperature_c, analysis.hotspots),
            use_container_width=True,
        )
    with right:
        st.subheader("Temperature statistics")
        a, b, c = st.columns(3)
        a.metric("Maximum", f"{analysis.statistics['max_c']:.2f} °C")
        b.metric("Mean", f"{analysis.statistics['mean_c']:.2f} °C")
        c.metric("Minimum", f"{analysis.statistics['min_c']:.2f} °C")
        st.write(
            f"Resolution: {analysis.statistics['width']} × "
            f"{analysis.statistics['height']}"
        )
        st.write(f"Detected hotspots: {len(analysis.hotspots)}")

    st.subheader("Hotspot diagnosis")
    if not analysis.diagnoses:
        st.success("No hotspot exceeded the configured absolute temperature threshold.")
    else:
        rows = []
        for hot, diagnosis in zip(analysis.hotspots, analysis.diagnoses):
            rows.append({
                "ID": hot.hotspot_id,
                "Severity": diagnosis.severity,
                "Area (px)": hot.area_pixels,
                "Max (°C)": round(diagnosis.max_temperature_c, 2),
                "Background (°C)": (
                    None if diagnosis.background_temperature_c is None
                    else round(diagnosis.background_temperature_c, 2)
                ),
                "Delta (°C)": (
                    None if diagnosis.delta_temperature_c is None
                    else round(diagnosis.delta_temperature_c, 2)
                ),
                "Message": diagnosis.message,
            })
        st.dataframe(rows, use_container_width=True, hide_index=True)

    with st.sidebar:
        st.header("Optional RGB YOLO")
        weights = st.file_uploader("Upload YOLO .pt weights", type=["pt"])
        confidence = st.slider("YOLO confidence", 0.05, 0.95, 0.50, 0.05)
        rgb_file = st.file_uploader("Upload RGB image", type=["png", "jpg", "jpeg"])

    if rgb_file is not None and weights is not None:
        st.subheader("Independent RGB object detection")
        try:
            import cv2
            from PIL import Image

            rgb = np.asarray(Image.open(rgb_file).convert("RGB"))
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            with tempfile.NamedTemporaryFile(suffix=".pt", delete=False) as temp:
                temp.write(weights.getvalue())
                weight_path = temp.name
            try:
                detector = YOLODetector(weight_path, confidence=float(confidence))
                annotated, detections = detector.detect(bgr)
                st.image(
                    annotated,
                    caption="RGB detections; not geometrically fused with thermal image",
                    use_container_width=True,
                )
                st.json(detections)
            finally:
                Path(weight_path).unlink(missing_ok=True)
        except Exception as exc:
            st.error(f"YOLO inference failed: {type(exc).__name__}: {exc}")
    elif (rgb_file is None) != (weights is None):
        st.info("Upload both an RGB image and a .pt model to run RGB detection.")

    st.caption(
        "WARNING: 5 °C / 10 °C delta values are development thresholds, "
        "not validated electrical safety criteria."
    )
    if st.button("Prepare downloadable report"):
        with tempfile.TemporaryDirectory() as directory:
            paths = write_report(analysis, directory)
            image = render_thermal(frame.temperature_c, analysis.hotspots)
            import cv2

            image_path = Path(directory) / "thermal_heatmap.png"
            cv2.imwrite(
                str(image_path),
                cv2.cvtColor(image, cv2.COLOR_RGB2BGR),
            )
            st.download_button(
                "Download JSON report",
                Path(paths["json"]).read_bytes(),
                file_name="thermal_diagnosis_report.json",
                mime="application/json",
            )
            st.download_button(
                "Download CSV report",
                Path(paths["csv"]).read_bytes(),
                file_name="thermal_diagnosis_report.csv",
                mime="text/csv",
            )
            st.download_button(
                "Download heatmap PNG",
                image_path.read_bytes(),
                file_name="thermal_heatmap.png",
                mime="image/png",
            )


def main():
    st.set_page_config(
        page_title="SIMTOFLY Thermal Diagnosis",
        layout="wide",
    )
    st.title("SIMTOFLY | Power-Line Thermal Diagnosis")
    st.caption("v1.0.0 · Live independent RGB + TC001 thermal monitoring")

    with st.sidebar:
        st.header("Input mode")
        mode = st.radio("Select camera or file input", ["Live Camera", "Upload File"])
        st.divider()
        st.header("Thermal settings")
        threshold = st.number_input("Hotspot threshold (°C)", value=28.0, step=0.5)
        min_area = st.number_input(
            "Minimum hotspot area (pixels)", min_value=1, value=4, step=1
        )
        warning = st.number_input("Warning delta (°C)", value=5.0, step=0.5)
        critical = st.number_input("Critical delta (°C)", value=10.0, step=0.5)

    if mode == "Live Camera":
        _show_live_mode(threshold, min_area, warning, critical)
    else:
        _show_upload_mode(threshold, min_area, warning, critical)


if __name__ == "__main__":
    main()
