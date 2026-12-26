# SIMTOFLY v0.4.0 Streamlit Control Station

v0.4.0 adds an initial empirical RGB-to-thermal registration and component-ROI hotspot analysis workflow while preserving the v0.3.9 flight, gimbal, camera streaming, and thermal diagnosis functions.

## Build and launch

```bash
cd ~/SIMTOFLY
python3 -m pip install --user -r integration/simtofly_dashboard/requirements.txt
source /opt/ros/humble/setup.bash
cd ~/SIMTOFLY/ros2_ws
colcon build --symlink-install --packages-up-to simtofly_control_gui simtofly_thermal_diagnosis simtofly_yolo_tower
source ~/SIMTOFLY/ros2_ws/install/setup.bash
ros2 run simtofly_control_gui control_gui
```

The previous PyQt5 GUI remains available as a fallback:

```bash
ros2 run simtofly_control_gui control_gui_legacy
```

## v0.4.0 RGB-to-thermal workflow

1. RGB camera frames are handed off quickly by the `simtofly_yolo_tower` subscription callback to a separate latest-frame-only YOLO inference worker. New frames replace pending frames while inference is busy, preventing an unbounded stale-frame backlog.
2. The YOLO node publishes detections with the original RGB capture timestamp and image dimensions.
3. The dashboard maps each YOLO bounding box into thermal-image coordinates using six manual parameters.
4. The dashboard extracts that ROI from the latest received native Gazebo L16 thermal frame.
5. The existing thermal hotspot and anomaly pipeline analyzes only the component ROI.
6. The registration tab displays the matching annotated RGB frame, the latest thermal frame with transformed ROI/hotspots, and per-component ROI statistics.

### Six manual registration parameters

- Horizontal offset (thermal pixels)
- Vertical offset (thermal pixels)
- Horizontal scale
- Vertical scale
- Rotation (degrees)
- ROI margin (percent)

The dashboard provides Near (~3 m), Medium (~5 m), and Far (~8 m) parameter profiles. These are user-tuned empirical profiles, not measured distance sensors or calibrated camera models. Save each profile to `~/.ros/simtofly_dashboard/rgb_thermal_profiles.json`.

The maximum RGB detection age defaults to 300 ms. It is measured from the original RGB image capture timestamp to the start of thermal ROI extraction, using Gazebo simulation time from `/clock`. There is intentionally no thermal-frame age gate: the ROI uses the latest thermal frame available to the dashboard.

The mapping is an image-space affine approximation that compensates for image-size ratio, scale, small rotation, and translation. It is not stereo calibration. Because the cameras have a baseline and observe a 3D scene, the mapping will not remain exact for arbitrary object depths, perspective changes, or camera/gimbal motion. Validate and tune each profile at a fixed inspection setup before interpreting diagnosis results.

## Existing modules preserved

- Integration: Gazebo/ArduPilot SITL, PC2/QGC UDP output, Gimbal Bridge, camera streaming, ROS topic health and process logs.
- Tower Detection: existing ROS YOLO node, annotated live image and JSON detection stream, optional offline RGB inference.
- Thermal Diagnosis: upload Celsius temperature_frame.npy or use live RGB + TC001 direct acquisition.
- Gimbal Control: Roll/Pitch/Yaw commands, center/reset, RGB zoom controls, measured joint feedback when available.
- Drone Control: MAVROS telemetry and bounded velocity pulses.
- History & Output: session/event history, snapshots, CSV and JSON exports.

## Current v0.4.0 test scope and limitations

- The new live registration tab currently uses the Gazebo ROS 2 camera source and the existing `/simtofly_yolo_tower/detections` topic. The physical-camera direct-acquisition preview remains available, but physical-camera YOLO worker fusion is not yet connected to this tab.
- YOLO weights are not bundled. Start the ROS live detector with a valid local `.pt` path in Tower Detection.
- Native thermal L16 values are converted using the model's configured 0.01 K/count scale before ROI analysis.
- Thermal thresholds are development/demo settings, not certified electrical safety limits.
- The uploaded `.npy` workflow remains an offline temperature-frame analysis path; reference-dataset comparison and automated camera calibration are future work.
- Video recording and hardware camera synchronization are not implemented.

## Logs and data

- Process logs: `~/.ros/simtofly_dashboard/logs`
- Session history: `~/.ros/simtofly_dashboard/sessions.jsonl`
- Snapshots: `~/.ros/simtofly_dashboard/snapshots`
- Registration profiles: `~/.ros/simtofly_dashboard/rgb_thermal_profiles.json`
