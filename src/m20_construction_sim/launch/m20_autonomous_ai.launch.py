import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('m20_construction_sim')
    slam_share = get_package_share_directory('slam_toolbox')
    nav2_share = get_package_share_directory('nav2_bringup')

    headless_arg = DeclareLaunchArgument('headless', default_value='false')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    x_arg = DeclareLaunchArgument('x', default_value='0.0')
    y_arg = DeclareLaunchArgument('y', default_value='0.0')
    z_arg = DeclareLaunchArgument('z', default_value='0.05')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0')
    model_path_arg = DeclareLaunchArgument('model_path', default_value='yolov8n.pt')
    conf_arg = DeclareLaunchArgument('conf_threshold', default_value='0.30')

    slam_params_file = os.path.join(pkg_share, 'config', 'slam_params.yaml')
    nav2_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    rviz_config_file = os.path.join(pkg_share, 'config', 'm20_ai_nav2.rviz')

    # 1. Construction World + Lynx M20 + Bridges + odom->base_footprint TF
    m20_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'm20_construction.launch.py')
        ),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'z': LaunchConfiguration('z'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )

    # 2. YOLOv8 Object Detection Node
    yolo_node = Node(
        package='m20_construction_sim',
        executable='yolo_detector_node.py',
        name='yolo_detector_node',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'conf_threshold': LaunchConfiguration('conf_threshold'),
            'device': 'auto',
            'use_sim_time': True,
        }],
    )

    # 3. Synchronized LiDAR + YOLO Sensor Fusion Node
    fusion_node = Node(
        package='m20_construction_sim',
        executable='lidar_yolo_fusion_node.py',
        name='lidar_yolo_fusion_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # 4. Online Async SLAM (map -> odom TF & /map)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params_file,
        }.items(),
    )

    # 5. Nav2 Navigation Stack (delayed 4s for /clock, /scan, /map, /m20/fusion/obstacles)
    nav2 = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_share, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'autostart': 'true',
                    'params_file': nav2_params_file,
                }.items(),
            )
        ],
    )

    # 6. RViz2 with AI Perception + Nav2 View
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        headless_arg,
        rviz_arg,
        x_arg,
        y_arg,
        z_arg,
        yaw_arg,
        model_path_arg,
        conf_arg,
        m20_sim,
        yolo_node,
        fusion_node,
        slam,
        nav2,
        rviz,
    ])
