
#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    default_params = PathJoinSubstitution([
        FindPackageShare("simtofly_precision_landing"),
        "config",
        "precision_landing.yaml"
    ])

    # =====================================================
    # ROBOT STATE PUBLISHER
    # =====================================================

    urdf_path = (
        Path.home()
        / "SIMTOFLY/ros2_ws/src/simtofly_description/urdf/iris_with_gimbal.urdf"
    )

    if not urdf_path.is_file():
        raise FileNotFoundError(f"URDF not found: {urdf_path}")

    robot_description = urdf_path.read_text()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": ParameterValue(
                    use_sim_time,
                    value_type=bool
                ),
            }
        ],
    )

    # =====================================================
    # LAUNCH DESCRIPTION
    # =====================================================

    return LaunchDescription([

        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true"
        ),

        DeclareLaunchArgument(
            "params_file",
            default_value=default_params
        ),

        # Robot State Publisher
        robot_state_publisher,

        # Gimbal Joint State Adapter
        Node(
            package="simtofly_precision_landing",
            executable="joint_state_adapter",
            name="simtofly_gimbal_joint_state_adapter",
            output="screen",
            parameters=[
                params_file,
                {"use_sim_time": use_sim_time}
            ]
        ),

        # Precision Landing Node
        Node(
            package="simtofly_precision_landing",
            executable="precision_landing_node",
            name="simtofly_precision_landing",
            output="screen",
            parameters=[
                params_file,
                {"use_sim_time": use_sim_time}
            ]
        ),

        # Landing Target Bridge
        Node(
            package="simtofly_precision_landing",
            executable="landing_target_bridge",
            name="simtofly_landing_target_bridge",
            output="screen",
            parameters=[
                params_file,
                {"use_sim_time": use_sim_time}
            ]
        ),

    ])