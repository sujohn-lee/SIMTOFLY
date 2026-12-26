# SIMTOFLY v0.4.1 Streamlit Control Station

v0.4.1 connects the existing RGB-to-thermal component diagnosis workflow to the physical RGB camera and TC001 thermal camera. The v0.4.0 Gazebo ROS 2 camera path remains available.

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

## v0.4.1 physical RGB-to-thermal workflow

1. Select **Physical Live Cameras (Direct Acquisition)** in the dashboard Camera Source selector.
2. In **Tower Detection → ROS live detector**, upload the YOLO `.pt` model. The physical pipeline reuses the saved model path; it does not require starting the Gazebo ROS detector.
3. Open **Tower Detection → Thermal diagnosis** and set the RGB and TC001 device paths if the defaults do not match the machine.
4. Open **Tower Detection → RGB → Thermal Registration** and click **Start physical dual-camera diagnosis**.
5. Set the enabled YOLO class names (comma-separated), choose the class ID for thermal diagnosis, and tune the six manual registration controls.
6. Every detection belonging to the selected class is mapped into its own TC001 thermal ROI and analyzed independently. Multiple insulators in one RGB frame therefore produce multiple diagnosis rows.

## Physical camera processing design

- `LiveCameraPair` owns independent RGB and TC001 capture threads with latest-frame buffers.
- The TC001 decoder preserves raw YUYV radiometry and converts the thermal uint16 payload using the existing `raw_uint16 / 64 - 273.15` conversion.
- `PhysicalYoloWorker` runs Ultralytics inference in a separate background thread. It processes newly captured RGB frames and retains only the latest result; it does not build an unbounded inference queue.
- The dashboard uses the original RGB capture's host-monotonic timestamp. The maximum RGB detection age (default 300 ms) is checked again immediately before thermal ROI extraction, so it includes YOLO inference and coordinate transformation.
- The latest thermal frame is used without a thermal-frame age rejection gate. Its age is displayed for observability only.
- RGB and thermal cameras are not hardware synchronized. The six registration controls are an empirical 2D image-space approximation, not stereo calibration; validate each profile at the inspection distance.

## Six manual registration parameters

- Horizontal offset (thermal pixels)
- Vertical offset (thermal pixels)
- Horizontal scale
- Vertical scale
- Rotation (degrees)
- ROI margin (percent)

Profiles are saved to `~/.ros/simtofly_dashboard/rgb_thermal_profiles.json`.

## Preserved functionality

- Gazebo simulation camera source and existing ROS YOLO detection path.
- Physical RGB + TC001 direct camera acquisition and thermal preview.
- YOLO model upload and class filtering.
- Multiple component detections and per-component thermal ROI diagnosis.
- Thermal diagnosis thresholds, hotspot analysis, and anomaly severity.
- Existing flight, gimbal, SITL, MAVROS, QGC stream, and history modules.

## Important limitations

- Physical RGB/thermal capture timestamps use host `time.monotonic()`; they are not hardware trigger timestamps.
- Manual RGB-to-thermal mapping cannot fully correct parallax or arbitrary depth changes.
- The default thermal thresholds are development settings, not certified electrical safety limits.
- Reference-dataset comparison, automated stereo calibration, and hardware camera synchronization are not implemented.
- YOLO weights are not bundled; upload a compatible local `.pt` model.

## Logs and data

- Process logs: `~/.ros/simtofly_dashboard/logs`
- Session history: `~/.ros/simtofly_dashboard/sessions.jsonl`
- Snapshots: `~/.ros/simtofly_dashboard/snapshots`
- Registration profiles: `~/.ros/simtofly_dashboard/rgb_thermal_profiles.json`
