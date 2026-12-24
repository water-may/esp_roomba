"""Bring-up launch: Roomba driver stack, SLAM and (optionally) Nav2.

Starts the three roomba_driver nodes over UDP to the ESP32, publishes the
static TF chain, and optionally includes slam_toolbox (mapping) and the Nav2
navigation stack. Defaults: use_slam:=true, use_nav2:=true.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build the launch description (static TFs + nodes + optional SLAM/Nav2)."""
    pkg_share = get_package_share_directory('roomba_driver')
    slam_toolbox_launch = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch',
        'online_async_launch.py',
    )
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'navigation_launch.py',
    )
    default_slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml')
    default_nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    use_slam = LaunchConfiguration('use_slam')
    use_nav2 = LaunchConfiguration('use_nav2')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_slam',
            default_value='true',
            description='Start slam_toolbox alongside the Roomba driver',
        ),
        DeclareLaunchArgument(
            'use_nav2',
            default_value='true',
            description='Start Nav2 for autonomous navigation and obstacle avoidance',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Path to slam_toolbox parameter YAML file',
        ),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=default_nav2_params,
            description='Path to Nav2 parameter YAML file',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='odom_to_base_footprint',
            # NOTE: duplicates the dynamic odom->base_footprint published by odometry_node.
            arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_footprint'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_base_link',
            # NOTE: duplicates udp_bridge.publish_static_base_link().
            arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser',
            # Laser mount offset: 10 cm forward, 8 cm up from base_link.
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            condition=IfCondition(use_nav2),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': nav2_params_file,
            }.items(),
        ),
    ])