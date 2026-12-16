"""
slam.launch.py - build a map of the arena with slam_toolbox, using the robot's own LiDAR.

    ros2 launch my_bot_description slam.launch.py

This wraps slam_toolbox's own online_async_launch.py rather than starting the node
directly. slam_toolbox is a LIFECYCLE node: starting the process is not enough, it has
to be configured and activated before it will subscribe to /scan or publish /map.
Its own launch file performs those transitions; our parameters come from
config/slam_params.yaml.

Drive the robot around with forklift_teleop.py while this runs, then save the map:

    ros2 run nav2_map_server map_saver_cli -f ~/pde4430_ws/arena_map \
        --ros-args -p use_sim_time:=true

Map with the objects removed, so they are not baked in as walls:
    ros2 launch my_bot_description forklift_bay.launch.py spawn_objects:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('my_bot_description')
    slam_share = get_package_share_directory('slam_toolbox')
    params = os.path.join(pkg_share, 'config', 'slam_params.yaml')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'slam_params_file': LaunchConfiguration('params_file'),
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=params),
        slam,
    ])
