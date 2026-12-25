# SIMTOFLY v0.3.8 Streamlit Main GUI

Install:
python3 -m pip install --user -r ~/SIMTOFLY/integration/simtofly_dashboard/requirements.txt

Launch:
cd ~/SIMTOFLY
source /opt/ros/humble/setup.bash
source ~/SIMTOFLY/ros2_ws/install/setup.bash
ros2 run simtofly_control_gui control_gui

Legacy PyQt5 fallback:
ros2 run simtofly_control_gui control_gui_legacy

Modules: Integration, Tower Detection, Gimbal Control, Drone Control, History & Output.
Safety: dashboard stops only its own tracked process groups; flight movement uses bounded velocity pulses with automatic zero-velocity timeout; no arm/takeoff/land controls. RGB and TC001 are not hardware synchronized. Thermal thresholds are not certified safety limits. Camera/video recording and synchronized fusion are not implemented yet.
