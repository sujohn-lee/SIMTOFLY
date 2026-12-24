# SIMTOFLY Thermal Diagnosis v1.0.0

A modular thermal-image analysis package in the SIMTOFLY ROS 2 workspace.

## Included
- Load a 2D NumPy temperature matrix in degrees Celsius.
- Calculate min/max/mean/median/std and hottest-pixel location.
- Detect connected hotspot regions using a configurable absolute threshold.
- Compare each hotspot with a local ring of surrounding non-hot pixels.
- Classify delta-temperature anomalies as NORMAL, WARNING, CRITICAL or UNKNOWN.
- Export JSON/CSV reports and a PNG heatmap.
- Optional independent RGB YOLO detection using a user-selected Ultralytics .pt model.
- Streamlit GUI for NPY thermal input and optional RGB still-image detection.

RGB/thermal video synchronization, physical camera acquisition, geometric calibration, pixel registration and RGB/thermal fusion are intentionally deferred to the Gazebo SITL stage. Future adapters can be added without rewriting the thermal analysis core.

## Input
Input must be a finite 2D NumPy array in Celsius. The current camera extraction convention is:

    temperature_c = raw_uint16.astype("float32") / 64.0 - 273.15

Do not pass raw YUYV bytes directly. Extract the temperature plane first and save it as temperature_frame.npy.

## Build
From the repository root:

    cd ros2_ws
    source /opt/ros/humble/setup.bash
    colcon build --packages-select simtofly_thermal_diagnosis
    source install/setup.bash

## CLI
    ros2 run simtofly_thermal_diagnosis thermal-diagnosis \
      --input /absolute/path/to/temperature_frame.npy \
      --output /absolute/path/to/thermal_output

Or from the repository root:

    PYTHONPATH=ros2_ws/src/simtofly_thermal_diagnosis:$PYTHONPATH \
    python3 -m simtofly_thermal_diagnosis.cli \
      --input /absolute/path/to/temperature_frame.npy

## Tests
    cd ros2_ws/src/simtofly_thermal_diagnosis
    PYTHONPATH=. python3 -m pytest -q tests

## GUI
Install optional dependencies in the existing Python environment:

    python3 -m pip install streamlit matplotlib pillow ultralytics

Run from the repository root:

    streamlit run ros2_ws/src/simtofly_thermal_diagnosis/simtofly_thermal_diagnosis/app/streamlit_app.py

The GUI accepts an NPY thermal matrix and, optionally, an RGB still image plus a .pt YOLO model. It does not assume the two images share calibrated pixel coordinates.

## Threshold warning
Defaults are hotspot threshold 28 °C, minimum area 4 pixels, warning delta 5 °C and critical delta 10 °C. These are development/demo settings only, not validated electrical safety limits. Calibrate them for camera emissivity, ambient conditions, component type and inspection standards before operational use.


## TC001 live camera acquisition (experimental)

The `camera/` module adds an experimental live adapter for the TC001 stream
verified during development on `/dev/video0`:

- V4L2 format: YUYV, 640x1024, approximately 15 FPS.
- First 640x512 section: retained as packed YUYV and converted to BGR only for preview.
- Second 640x512 section: decoded as little-endian uint16 radiometry.
- Temperature conversion: `raw_uint16 / 64.0 - 273.15` Celsius.
- Repeated frames are retained and counted; they are not silently dropped.

### Run a 60-frame capture test

Build and source the workspace, then run:

```bash
ros2 run simtofly_thermal_diagnosis tc001-live-test \
  --device /dev/video0 \
  --frames 60 \
  --save-dir ~/tc001_live_output
```

For continuous capture with optional preview windows (press q to stop):

```bash
ros2 run simtofly_thermal_diagnosis tc001-live-test \
  --device /dev/video0 \
  --frames 0 \
  --display \
  --save-dir ~/tc001_live_output
```

The command saves the latest temperature matrix, raw uint16 thermal plane and
visible preview image. The thermal preview uses per-frame relative color
normalization; it is for visualization, not calibrated temperature coloring.

### Important capture limitation

The live adapter requests raw YUYV from OpenCV's V4L2 backend with
`CAP_PROP_CONVERT_RGB=0` and validates the returned array shape. Some OpenCV
builds ignore this property and return a converted 3-channel image. In that
case the adapter deliberately stops with an explanatory error rather than
decoding altered bytes as temperature. Use the V4L2 raw capture test or a
dedicated raw V4L2/GStreamer appsink adapter if this occurs.

This is an experimental camera adapter, not yet a ROS 2 camera node. Validate
the camera's temperature accuracy against a suitable reference before
operational inspection. The current 28 C hotspot threshold and anomaly limits
remain development settings, not certified electrical safety limits.
