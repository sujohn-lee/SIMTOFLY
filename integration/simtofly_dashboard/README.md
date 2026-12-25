# SIMTOFLY v0.3.8 Streamlit Main GUI

## Install and build

```bash
cd ~/SIMTOFLY
python3 -m pip install --user -r integration/simtofly_dashboard/requirements.txt
source /opt/ros/humble/setup.bash
cd ~/SIMTOFLY/ros2_ws
colcon build --symlink-install --packages-up-to simtofly_control_gui simtofly_thermal_diagnosis
source ~/SIMTOFLY/ros2_ws/install/setup.bash
ros2 run simtofly_control_gui control_gui
```

The previous PyQt5 GUI remains available as a fallback:
```bash
ros2 run simtofly_control_gui control_gui_legacy
```

## Modules

- Integration: Gazebo/ArduPilot SITL, PC2/QGC UDP output, Gimbal Bridge, camera streaming, ROS topic health and process logs.
- Tower Detection: existing ROS YOLO node, annotated live image and JSON detection stream, optional offline RGB inference.
- Thermal Diagnosis: upload Celsius temperature_frame.npy or use live RGB plus TC001 cameras (defaults /dev/video2 and /dev/video0). The camera streams are sequential, not hardware synchronized or geometrically registered.
- Gimbal Control: Roll/Pitch/Yaw commands, center/reset, Gazebo zoom in/out/reset, measured joint feedback when available.
- Drone Control: MAVROS telemetry and bounded velocity pulses.
- History & Output: session/event history, camera snapshot files, CSV and JSON exports.

## Important requirements and limitations

- Tower detection requires an existing YOLO .pt weights file. Model weights are not bundled in this branch; enter the absolute file path in Tower Detection. Install Ultralytics separately if it is not already available in the ROS Python environment.
- Flight controls do not arm, take off or land. Each click sends a short velocity pulse and the backend publishes zero velocity automatically within 0.75 seconds. This is not a continuous hold-to-move control.
- Process stop only affects process groups started by this dashboard. No broad pkill cleanup is performed.
- Thermal thresholds are development/demo settings, not certified electrical safety limits.
- Video recording, synchronized RGB/thermal fusion, geometric registration and automated calibration are not implemented in this initial dashboard.
- Process logs are written under ~/.ros/simtofly_dashboard/logs; session history under ~/.ros/simtofly_dashboard/sessions.jsonl; snapshots under ~/.ros/simtofly_dashboard/snapshots.
