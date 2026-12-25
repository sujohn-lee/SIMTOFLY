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
- Streamlit GUI with live independent RGB + TC001 thermal preview, plus offline NPY analysis and optional RGB still-image YOLO detection.

Independent RGB and TC001 thermal camera acquisition is available in the experimental Streamlit Live Camera mode. Hardware frame synchronization, geometric calibration, pixel registration and RGB/thermal fusion remain deferred. The two live streams must not be treated as synchronized or pixel-aligned.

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

The GUI has two modes:

- **Live Camera:** defaults to independent RGB camera `/dev/video2` and TC001 thermal camera `/dev/video0`. Click **Start cameras** to open both feeds and **Stop cameras** to release them. Device paths and requested FPS can be changed in the sidebar.
- **Upload File:** accepts a Celsius `.npy` temperature matrix and, optionally, an RGB still image plus a `.pt` YOLO model.

Live refresh uses Streamlit fragments (Streamlit 1.37 or newer). If needed, upgrade with:

    python3 -m pip install --user --upgrade streamlit

The RGB and thermal cameras are read independently. Their frames are not hardware-synchronized or geometrically registered.

## Gazebo native thermal simulation stream (v0.3.9)

The Gazebo gimbal model uses a native `type="thermal"` sensor with a 640x480
L16 image at 10 Hz. The raw image topic remains
`/thermal_camera/image`; it is the source for ROS 2 thermal acquisition and
temperature diagnosis.

The Gazebo `GstCameraPlugin` has a thermal mode for the QGroundControl video
path. It converts each unsigned 16-bit L16 sample to a display intensity using
the sensor's configured Kelvin range, applies the Inferno color map, and sends
the resulting H.264 video to UDP port 5601. This colorized stream is for visual
monitoring only; it does not replace or modify the raw L16 topic.

- RGB camera: UDP 5600 (existing RGB path, unchanged).
- Simulated thermal camera: UDP 5601 (native L16 -> Inferno -> H.264).
- In the dashboard, select **Thermal** under QGC video streaming to enable the
  thermal stream. Configure QGroundControl to receive UDP H.264 on port 5601.
- Thermal zoom is temporarily disabled for the native thermal sensor until a
  sensor-aware zoom implementation is available.

The display mapping currently uses 253.15 K to 655.35 K at 0.01 K per L16
count. These are simulation display limits, not a calibrated physical camera
measurement. Meaningful scene temperature contrast also requires thermal
properties / temperatures to be assigned to the simulated visual objects.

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


### Live dual-camera GUI

Confirm the device mapping before starting the dashboard:

    ls -l /dev/v4l/by-id/
    v4l2-ctl -d /dev/video2 --list-formats-ext

Run the GUI from the repository root after building and sourcing the ROS 2 workspace:

    cd ~/SIMTOFLY
    source /opt/ros/humble/setup.bash
    source ~/SIMTOFLY/ros2_ws/install/setup.bash
    streamlit run ros2_ws/src/simtofly_thermal_diagnosis/simtofly_thermal_diagnosis/app/streamlit_app.py

Open http://localhost:8501, select **Live Camera**, and click **Start cameras**. The default devices are RGB `/dev/video2` and TC001 thermal `/dev/video0`.

If the RGB device path differs, update it in the GUI sidebar. Ensure the user has permission to access both video devices. Stop the streams with **Stop cameras** before closing the page or using the devices in another application.
