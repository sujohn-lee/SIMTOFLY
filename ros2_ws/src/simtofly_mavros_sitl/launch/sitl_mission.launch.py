#!/usr/bin/env python3


import shlex
import uuid

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PythonExpression

# Source ROS + this workspace overlay (bash -c skips ~/.bashrc).
ROS_SETUP = (
    'source /opt/ros/humble/setup.bash\n'
    'source $HOME/SIMTOFLY/ros2_ws/install/setup.bash\n'
)

# ---- Readiness gates (bounded wait-loops) --------------------------------
# Gazebo ready := the ArduPilot plugin has bound its FDM port (UDP 9002, taken
# from the iris model.sdf <fdm_port_in>). Cap ~120s, then proceed anyway.

WAIT_GAZEBO = (
    'echo "[SITL] Doi Gazebo san sang (plugin FDM cong 9002)..."\n'
    'for i in $(seq 1 120); do\n'
    '  ss -lun 2>/dev/null | grep -qE ":9002\\b" && break\n'
    '  ss -ltn 2>/dev/null | grep -qE ":9002\\b" && break\n'
    '  sleep 1\n'
    'done\n'
    'echo "[SITL] Gazebo san sang -> khoi dong SITL"\n'
)

# SITL ready := the master MAVLink port (TCP 5760) is listening.
WAIT_SITL = (
    'echo "[MAVROS] Doi SITL san sang (master TCP 5760)..."\n'
    'for i in $(seq 1 120); do\n'
    '  ss -ltn 2>/dev/null | grep -qE ":5760\\b" && break\n'
    '  sleep 1\n'
    'done\n'
    'echo "[MAVROS] SITL san sang -> khoi dong MAVROS"\n'
)

# MAVROS ready := /mavros/state publishes connected: true. timeout per poll so a
# missing topic (MAVROS not up yet) cannot block the loop.
WAIT_MAVROS = (
    'echo "[MISSION] Doi MAVROS connected (/mavros/state)..."\n'
    'for i in $(seq 1 100); do\n'
    '  timeout 3 ros2 topic echo --once /mavros/state 2>/dev/null '
    '| grep -qE "^connected: true" && break\n'
    '  sleep 1\n'
    'done\n'
    'echo "[MISSION] MAVROS connected -> chay mission"\n'
)

# ---- Step commands -------------------------------------------------------

GAZEBO_CMD = (
    # Match the verified manual Gazebo Harmonic environment.
    'source /opt/ros/humble/setup.bash\n'
    'source $HOME/SIMTOFLY/ros2_ws/install/setup.bash\n'
    'source $HOME/SIMTOFLY/gz_ws/install/setup.bash\n'
    'export GZ_VERSION=harmonic\n'
    
    'unset QT_QPA_PLATFORM_PLUGIN_PATH\n'
    'unset QT_QPA_FONTDIR\n'
    
    'unset GZ_SIM_SYSTEM_PLUGIN_PATH GZ_SIM_PLUGIN_PATH GZ_SIM_RESOURCE_PATH\n'

    'GZ_PLUGIN_DIR="$HOME/SIMTOFLY/gz_ws/install/ardupilot_gazebo/lib/ardupilot_gazebo"\n'
    'if [ ! -d "$GZ_PLUGIN_DIR" ]; then echo "[Gazebo] Plugin directory not found: $GZ_PLUGIN_DIR"; exit 1; fi\n'
    'export GZ_SIM_SYSTEM_PLUGIN_PATH="$GZ_PLUGIN_DIR"\n'
    'export GZ_SIM_PLUGIN_PATH="$GZ_PLUGIN_DIR"\n'
    'export GZ_SIM_RESOURCE_PATH="$HOME/SIMTOFLY/gz_ws/src/ardupilot_gazebo/models:$HOME/SIMTOFLY/gz_ws/src/ardupilot_gazebo/worlds:$HOME/SIMTOFLY/gz_ws/src/drone_vision"\n'
    'echo "[Gazebo] Starting Gazebo Harmonic with SIMTOFLY plugins"\n'
    'gz sim -v4 -r '
)

# 3b) Depth bridge - the D435i depth stream into ROS. ONLY for mission_gates:
#     gate_detect ranges the ring off depth, and without this it silently falls back
#     to its mono estimate (which reads ~15 mm short). Colour needs no bridge -- it
#     still arrives as H264/RTP on UDP 5600 via GstCameraPlugin.
BRIDGE_CMD = (
    'source /opt/ros/humble/setup.bash\n'
    + WAIT_GAZEBO +
    'ros2 run ros_gz_bridge parameter_bridge '
    "'/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'"
)


# 2) ArduPilot SITL bound to Gazebo (absolute sim_vehicle.py path -> no PATH dep).
#    Waits for Gazebo's FDM port first.
SITL_CMD = WAIT_GAZEBO + (
    'cd $HOME/ardupilot/ArduCopter\n'
    '$HOME/ardupilot/Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris '
    '--model JSON --map --console '
    '--out=udp:127.0.0.1:14550 '
    # '--out=udp:${SIMTOFLY_PC2_IP:-192.168.1.115}:${SIMTOFLY_PC2_PORT:-14551}'
    '"$SIMTOFLY_PC2_OUT"'
)

# 3) MAVROS - apm.launch with the `param` plugin denied, because that plugin aborts
#    MAVROS outright on duplicate parameter replies, which a half-speed sim produces at
#    random (std::future_error: Promise already satisfied). apm.launch hardcodes its
#    plugin list, so we ship our own launch instead. See mavros_apm.launch.py.
#    Waits for SITL's master port first.

MAVROS_CMD = (
    ROS_SETUP
    + WAIT_SITL +
    'ros2 launch simtofly_mavros_sitl mavros_apm.launch.py fcu_url:=udp://:14550@'
)


def gnome_term(title, *parts, condition=None):
    """Run a launch-managed child process.

    For dashboard/GUI lifecycle management, use_gnome_terminal:=false so
    ROS 2 launch owns the actual Gazebo/SITL/MAVROS processes. The Gazebo GUI
    still opens on the inherited DISPLAY; a terminal window is not required.
    """
    def _make_action(context):
        use_terminal = (
            LaunchConfiguration('use_gnome_terminal').perform(context).lower()
            in ('1', 'true', 'yes')
        )

        # Resolve launch substitutions and assemble ONE shell command.
        # Passing world as a separate bash -lc argument would set $0 rather
        # than append it to "gz sim ...", so concatenate it explicitly.
        command = ''.join(
            part if isinstance(part, str) else part.perform(context)
            for part in parts
        )

        if use_terminal:
            return [ExecuteProcess(
                prefix=f'gnome-terminal --title={title} --',
                cmd=['bash', '-lc', command + '\nexec bash'],
                output='screen',
                condition=condition,
            )]

        return [ExecuteProcess(
            cmd=['bash', '-lc', command],
            output='screen',
            condition=condition,
        )]

    return OpaqueFunction(function=_make_action)

def sitl_terminal():
    """Run interactive SITL in a uniquely owned tmux session.

    GNOME Terminal only attaches to tmux. ROS 2 launch owns the terminal
    client and removes the specific tmux session during shutdown.
    """
    def _make_action(context):
        session = "simtofly_sitl_" + uuid.uuid4().hex[:10]

        # Keep a shell open after SITL exits so its final output remains visible.
        sitl_shell = SITL_CMD + "\nexec bash"

        create_session = (
            "tmux new-session -d -s "
            + shlex.quote(session)
            + " bash -lc "
            + shlex.quote(sitl_shell)
        )

        attach_terminal = (
            "exec gnome-terminal --wait --title=SITL -- "
            "tmux attach-session -t "
            + shlex.quote(session)
        )

        wrapper = create_session + "\n" + attach_terminal

        cleanup = ExecuteProcess(
            cmd=["tmux", "kill-session", "-t", session],
            output="screen",
        )

        return [
            RegisterEventHandler(
                OnShutdown(on_shutdown=[cleanup])
            ),
            ExecuteProcess(
                cmd=["bash", "-lc", wrapper],
                output="screen",
            ),
        ]

    return OpaqueFunction(function=_make_action)


def generate_launch_description():
    mission = LaunchConfiguration('mission')
    world = LaunchConfiguration('world')

    # The vision window only makes sense for the human-follow controller:
    # person_follow publishes /follow/command + /follow/target, which only
    # `trackinghuman` consumes. For any other mission it stays closed.
    vision_on = IfCondition(
        PythonExpression(["'", mission, "' == 'trackinghuman'"]))

    # The gates mission is camera-driven too: gate_detect reads the D435i colour
    # stream, ranges the ring off the D435i depth stream, and publishes /gate/obs,
    # which mission_gates flies through. Gates both its vision window and its depth
    # bridge -- the bridge is useless to every other mission.
    gates_on = IfCondition(
        PythonExpression(["'", mission, "' == 'mission_gates'"]))

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_gnome_terminal',
            default_value='true',
            description='Open separate terminal windows (false for managed dashboard launch).',
        ),
        DeclareLaunchArgument(
            'mission',
            default_value='mission_simple',
            description='Mission executable: mission_simple | mission_circle | '
                        'mission_gates | trackinghuman | verify_frame',
        ),
        # The world follows the mission unless you say otherwise: mission_gates only
        # makes sense over gates_course.sdf (it is the world with the ring in it), and
        # every other mission wants the runway. Still overridable -- pass world:= to
        # fly any mission over any world.
        DeclareLaunchArgument(
            'world',
            default_value=PythonExpression(
                ["'gates_course.sdf' if '", mission,
                 "' == 'mission_gates' else 'iris_runway.sdf'"]),
            description='Gazebo world, by bare filename (resolved off '
                        'GZ_SIM_RESOURCE_PATH): iris_runway.sdf | gates_course.sdf. '
                        'Defaults to gates_course.sdf when mission:=mission_gates.',
        ),

        # All windows open at once. Ordering is enforced by the wait-loops
        # inside each window, not by timers.
        gnome_term('Gazebo', GAZEBO_CMD, world),
        gnome_term('SITL', SITL_CMD),
        # sitl_terminal(),
        gnome_term('MAVROS', MAVROS_CMD),
        gnome_term(
            'Mission',
            ROS_SETUP + WAIT_MAVROS + 'ros2 run simtofly_mavros_sitl ', mission,
        ),

        
        # Vision node (person detect + ReID) -> publishes /follow/*. Opens ONLY
        # when mission == trackinghuman. Needs torch/ultralytics/opencv in the
        # ROS python env + a real camera (see src/simtofly_vision/README.md);
        # if those are missing it fails visibly in its own window, harmless to
        # the rest of the stack.
        
        gnome_term(
            'Vision',
            ROS_SETUP + 'ros2 run simtofly_vision person_follow',
            condition=vision_on,
        ),

        # D435i depth -> ROS. Opens ONLY when mission == mission_gates, and gate_detect
        # is useless without it: it would keep running, but on its mono ring-size
        # estimate instead of the depth it was rebuilt around.
        
        #gnome_term('DepthBridge', BRIDGE_CMD, condition=gates_on),
	


    ])
