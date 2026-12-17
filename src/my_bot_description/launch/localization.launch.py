"""
localization.launch.py - run on the SAVED map instead of mapping from scratch.

    ros2 launch my_bot_description localization.launch.py

Use this INSTEAD OF slam.launch.py when you already have a map and just want to
navigate on it. The whole arena appears in RViz immediately, rather than being
rebuilt by driving around.

It starts two things from nav2_bringup:
  map_server - publishes maps/arena_map.yaml on /map
  amcl       - particle filter that works out where the robot is on that map,
               publishing the map -> odom transform that slam_toolbox used to provide

After launching, set the robot's starting pose once: click "2D Pose Estimate" in
RViz and drag an arrow on the start pad pointing at the bay. AMCL needs a rough
starting guess; it converges within a metre or two of driving.

Use slam.launch.py instead when you want to BUILD a map.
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
    map_yaml = os.path.join(pkg_share, 'maps', 'arena_map.yaml')
    params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('params_file'),
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=map_yaml,
                              description='map yaml to localize against'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=params),
        localization,
    ])
