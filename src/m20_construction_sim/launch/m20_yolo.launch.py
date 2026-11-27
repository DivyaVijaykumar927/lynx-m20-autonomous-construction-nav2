from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value='yolov8n.pt'),
        DeclareLaunchArgument('conf_threshold', default_value='0.30'),
        DeclareLaunchArgument('device', default_value='auto'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='m20_construction_sim',
            executable='yolo_detector_node.py',
            name='yolo_detector_node',
            output='screen',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
                'conf_threshold': LaunchConfiguration('conf_threshold'),
                'device': LaunchConfiguration('device'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
