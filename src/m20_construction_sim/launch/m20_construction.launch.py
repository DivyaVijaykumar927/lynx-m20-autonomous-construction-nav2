import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _launch_gz(context, *args, **kwargs):
    pkg_share = get_package_share_directory('m20_construction_sim')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    world_file = os.path.join(pkg_share, 'worlds', 'construction.sdf')
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    gz_args = f'-r -s {world_file}' if headless else f'-r {world_file}'
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': gz_args}.items(),
        )
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('m20_construction_sim')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    headless_arg = DeclareLaunchArgument(
        'headless', default_value='false',
        choices=['true', 'false'],
        description='Run Gazebo server only (no GUI)'
    )
    x_arg = DeclareLaunchArgument('x', default_value='0.0', description='M20 spawn X')
    y_arg = DeclareLaunchArgument('y', default_value='0.0', description='M20 spawn Y')
    z_arg = DeclareLaunchArgument('z', default_value='0.05', description='M20 spawn Z')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0', description='M20 spawn Yaw')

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
        value='ogre2'
    )

    world_file = os.path.join(worlds_path, 'construction.sdf')
    xacro_file = os.path.join(pkg_share, 'urdf', 'm20_construction.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 1. Launch Clearpath Construction World in Ignition Gazebo Fortress
    gazebo = OpaqueFunction(function=_launch_gz)

    # 2. Robot State Publisher (M20 TF & URDF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': True,
        }],
    )

    # 3. Spawn Lynx M20 (replaces Clearpath robot completely)
    spawn_m20 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'm20',
            '-string', robot_description_raw,
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    # 4. ROS <-> Ignition Gazebo Bridges
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='m20_gz_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/m20/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/m20/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
        ],
        output='screen',
    )

    # 5. Odometry -> TF Broadcaster (odom -> base_footprint)
    odom_tf = Node(
        package='m20_construction_sim',
        executable='odom_to_tf.py',
        name='odom_to_tf_broadcaster',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        headless_arg,
        x_arg,
        y_arg,
        z_arg,
        yaw_arg,
        set_resource_path,
        set_render_engine,
        gazebo,
        robot_state_publisher,
        spawn_m20,
        bridge,
        odom_tf,
    ])
