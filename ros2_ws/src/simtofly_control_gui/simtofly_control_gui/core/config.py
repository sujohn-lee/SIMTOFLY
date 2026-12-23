
from pathlib import Path

APP_VERSION = "6.0.0"

# SIMTOFLY 6.0 project workspace
WORKSPACE = Path.home() / "SIMTOFLY"

# Environment setup files
ROS_SETUP = Path("/opt/ros/humble/setup.bash")
GZ_SETUP = WORKSPACE / "gz_ws/install/setup.bash"
WS_SETUP = WORKSPACE / "ros2_ws/install/setup.bash"

# Application logs
LOG_DIR = Path.home() / ".ros/simtofly_control_gui/logs"

# ROS 2 topics
VELOCITY_TOPIC = "/mavros/setpoint_velocity/cmd_vel_unstamped"

CAMERA_TOPIC = (
    "/world/iris_runway/model/iris_with_gimbal/model/gimbal/"
    "link/pitch_link/sensor/camera/image/enable_streaming"
)

CAMERA_ZOOM_TOPIC = "/model/gimbal/sensor/camera/zoom/cmd_zoom"
CAMERA_ZOOM_MAX = 30.0

# Communication defaults
DEFAULT_PC2_IP = "192.168.1.115"
DEFAULT_PC2_PORT = "14551"
