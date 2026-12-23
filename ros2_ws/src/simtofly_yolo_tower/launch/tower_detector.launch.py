import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    model = os.path.join(get_package_share_directory('simtofly_yolo_tower'), 'models', 'tic_small.pt')
    return LaunchDescription([
        DeclareLaunchArgument('image_topic', default_value='/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image'),
        DeclareLaunchArgument('model_path', default_value=model),
        DeclareLaunchArgument('confidence', default_value='0.35'),
        DeclareLaunchArgument('image_size', default_value='640'),
        DeclareLaunchArgument('target_class', default_value='Tower'),
        DeclareLaunchArgument('device', default_value=''),
        DeclareLaunchArgument('publish_all_classes', default_value='false'),
        #DeclareLaunchArgument('enabled_classes', default_value='Tower,Insulator,Conductor'),
        DeclareLaunchArgument('enabled_classes', default_value='Tower,Insulator'),
        Node(package='simtofly_yolo_tower', executable='tower_detector', name='tower_detector', output='screen',
             parameters=[{'use_sim_time': True,
                'image_topic': LaunchConfiguration('image_topic'),
                'model_path': LaunchConfiguration('model_path'),
                'confidence': LaunchConfiguration('confidence'),
                'image_size': LaunchConfiguration('image_size'),
                'target_class': LaunchConfiguration('target_class'),
                'device': LaunchConfiguration('device'),
                'publish_all_classes': LaunchConfiguration('publish_all_classes'),
                'enabled_classes': LaunchConfiguration('enabled_classes')}]),
    ])
