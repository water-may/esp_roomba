import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('roomba_core')

    slam_launch_file = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch', 'online_async_launch.py'
    )
    nav2_launch_file = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch', 'navigation_launch.py'
    )

    slam_params = os.path.join(pkg_share, 'config', 'slam_params.yaml')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # ---------- NEW: read URDF ----------
    urdf_path = '/home/nugas/roomba_ws/roomba.urdf'
    with open(urdf_path, 'r') as f:
        robot_description = f.read()
    # ------------------------------------

    return LaunchDescription([
        # 1. UDP bridge
        Node(
            package='roomba_core',
            executable='udp_bridge',
            name='robot_base',
            output='screen',
            parameters=[{'use_sim_time': False}],
        ),

        # 2. Coverage tracker
        # Node(
        #     package='roomba_core',
        #     executable='clean_tracker',
        #     name='cleaned_area',
        #     output='screen',
        #     parameters=[{'use_sim_time': False}],
        # ),

        # 3. Roomba driver
        Node(
            package='roomba_core',
            executable='roomba_driver',
            name='roomba_driver',
            output='screen',
            parameters=[{'use_sim_time': False}],
        ),


        # Node(
        #     package='roomba_core',
        #     executable='wanderer',
        #     name='wanderer',
        #     output='screen',
        #     parameters=[{'use_sim_time': False}],
        # ),


        # ---------- NEW: robot_state_publisher ----------
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
        ),
        # ------------------------------------------------

        # 4. SLAM
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch_file),
            launch_arguments={
                'use_sim_time': 'False',
                'slam_params_file': slam_params,
            }.items(),
        ),

        # 5. Nav2
        #IncludeLaunchDescription(
         #   PythonLaunchDescriptionSource(nav2_launch_file),
          #  launch_arguments={
          #      'use_sim_time': 'False',
         #       'params_file': nav2_params,
       #     }.items(),
      #  ),
    ])
