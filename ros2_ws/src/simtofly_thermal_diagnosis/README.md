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
