"""
nav2.launch.py - autonomous navigation with Nav2, on top of slam_toolbox.

Terminal 1:  ros2 launch my_bot_description forklift_bay.launch.py
Terminal 2:  ros2 launch my_bot_description slam.launch.py
Terminal 3:  ros2 launch my_bot_description nav2.launch.py
Terminal 4:  rviz2       (add Map and LaserScan, then use the "2D Goal Pose" button)

Nav2 only drives the robot. Choosing the goal (the bay opening, an object) is your job:
either click it in RViz, or publish a PoseStamped on /goal_pose from your own node.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('my_bot_description')
    nav2_share = get_package_share_directory('nav2_bringup')
    params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('params_file'),
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=params),
        nav2,
    ])
