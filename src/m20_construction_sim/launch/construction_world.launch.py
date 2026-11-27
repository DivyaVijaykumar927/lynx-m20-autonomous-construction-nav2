import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('m20_construction_sim')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    headless_arg = DeclareLaunchArgument(
        'headless', default_value='false',
        choices=['true', 'false'],
        description='Run Gazebo server only (no GUI)'
    )

    meshes_path = os.path.join(pkg_share, 'meshes')
    worlds_path = os.path.join(pkg_share, 'worlds')
    existing_resource_path = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    resource_paths = [meshes_path, worlds_path]
    if existing_resource_path:
        resource_paths.append(existing_resource_path)

    set_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=':'.join(resource_paths)
    )

    set_render_engine = SetEnvironmentVariable(
        name='IGN_GAZEBO_RENDER_ENGINE',
        value='ogre'
    )

    world_file = os.path.join(worlds_path, 'construction.sdf')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world_file}'
        }.items(),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
    )

    return LaunchDescription([
        headless_arg,
        set_resource_path,
        set_render_engine,
        gazebo,
        clock_bridge,
    ])
