import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('roomba_driver')
    slam_toolbox_launch = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch',
        'online_async_launch.py',
    )
    default_slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml')

    use_slam = LaunchConfiguration('use_slam')
    slam_params_file = LaunchConfiguration('slam_params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_slam',
            default_value='true',
            description='Start slam_toolbox alongside the Roomba driver',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Path to slam_toolbox parameter YAML file',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_base_link',
            arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=['0.1', '0', '0.08', '0', '0', '0', 'base_link', 'laser_frame'],
        ),
        Node(
            package='roomba_driver',
            executable='udp_bridge',
            name='udp_bridge',
            output='screen',
        ),
        Node(
            package='roomba_driver',
            executable='hardware_node',
            name='hardware_node',
            output='screen',
        ),
        Node(
            package='roomba_driver',
            executable='odometry_node',
            name='odometry_node',
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_toolbox_launch),
            condition=IfCondition(use_slam),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': slam_params_file,
            }.items(),
        ),
    ])