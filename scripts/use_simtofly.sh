
#!/bin/bash

# ==========================================
# SIMTOFLY WORKSPACE ENVIRONMENT
# ==========================================

# ROS 2 Humble
source /opt/ros/humble/setup.bash

# SIMTOFLY ROS 2 workspace
if [ -f "$HOME/SIMTOFLY/ros2_ws/install/setup.bash" ]; then
    source "$HOME/SIMTOFLY/ros2_ws/install/setup.bash"
fi

# SIMTOFLY Gazebo workspace
if [ -f "$HOME/SIMTOFLY/gz_ws/install/setup.bash" ]; then
    source "$HOME/SIMTOFLY/gz_ws/install/setup.bash"
fi

# Remove other project's Gazebo paths
unset GZ_SIM_SYSTEM_PLUGIN_PATH
unset GZ_SIM_PLUGIN_PATH
unset GZ_SIM_RESOURCE_PATH

# SIMTOFLY Gazebo paths
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/SIMTOFLY/gz_ws/install/lib"
export GZ_SIM_PLUGIN_PATH="$HOME/SIMTOFLY/gz_ws/install/lib"

export GZ_SIM_RESOURCE_PATH="$HOME/SIMTOFLY/gz_ws/src/ardupilot_gazebo/models:$HOME/SIMTOFLY/gz_ws/src/ardupilot_gazebo/worlds:$HOME/SIMTOFLY/gz_ws/src/drone_vision"

# Workspace directory
cd "$HOME/SIMTOFLY/gz_ws"

# Terminal identification
export PS1="[SIMTOFLY] \u@\h:\w\$ "

echo "=========================================="
echo " SIMTOFLY ENVIRONMENT ACTIVATED"
echo "=========================================="
echo "ROS 2: Humble"
echo "ROS2 Workspace: ~/SIMTOFLY/ros2_ws"
echo "Gazebo Workspace: ~/SIMTOFLY/gz_ws"
echo "=========================================="
