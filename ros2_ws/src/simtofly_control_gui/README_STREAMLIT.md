# SIMTOFLY v0.3.8 Main GUI

The primary control GUI is Streamlit. The former PyQt5 station is retained as a fallback.

Install and build:
```bash
cd ~/SIMTOFLY
python3 -m pip install --user -r integration/simtofly_dashboard/requirements.txt
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-up-to simtofly_control_gui simtofly_thermal_diagnosis
source ~/SIMTOFLY/ros2_ws/install/setup.bash
ros2 run simtofly_control_gui control_gui
```

Legacy PyQt5:
```bash
ros2 run simtofly_control_gui control_gui_legacy
```

The dashboard contains Integration, Tower Detection, Thermal Diagnosis, Gimbal Control, Drone Control and History & Output. See integration/simtofly_dashboard/README.md for details and limitations.
