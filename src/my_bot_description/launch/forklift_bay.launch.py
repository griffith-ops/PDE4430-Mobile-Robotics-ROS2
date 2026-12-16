"""
forklift_bay.launch.py - start the teacher's assessment_bay world and spawn the forklift in it.

    ros2 launch my_bot_description forklift_bay.launch.py
    ros2 launch my_bot_description forklift_bay.launch.py yaw:=1.5708   # other way round
    ros2 launch my_bot_description forklift_bay.launch.py spawn_objects:=false drive_type:=skid

Arguments
  x, y, yaw       where the forklift appears (m, m, rad). Default = start pad (0, -2.6),
                  yaw -1.5708 so the forks (robot -x side) face the bay (+y)
  drive_type      diff (default) or skid
  render_engine   ogre2 (default) or ogre. MUST be ogre2 for the LiDAR: the gpu_lidar
                  sensor renders its rays on the GPU, and the ogre engine silently fails
                  to do that - every ray comes back as range_min while the GUI looks fine.
                  Only fall back to ogre (no working LiDAR) if ogre2 will not start.
  spawn_objects, layout, seed, headless  -> passed to assessment_bay
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('my_bot_description')
    bay_share = get_package_share_directory('assessment_bay')

    xacro_file = os.path.join(pkg_share, 'urdf', 'fork_bot.urdf.xacro')
    bridge_cfg = os.path.join(pkg_share, 'config', 'forklift_bridge.yaml')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' drive_type:=', LaunchConfiguration('drive_type')]),
        value_type=str)

    # So Gazebo can find package://my_bot_description/meshes/... (must be set before Gazebo starts)
    resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.dirname(pkg_share), ':',
               os.environ.get('GZ_SIM_RESOURCE_PATH', '')])

    # 1. Teacher's world (unchanged), with its arguments passed through
    bay = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bay_share, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={
            'render_engine': LaunchConfiguration('render_engine'),
            'spawn_objects': LaunchConfiguration('spawn_objects'),
            'layout': LaunchConfiguration('layout'),
            'seed': LaunchConfiguration('seed'),
            'headless': LaunchConfiguration('headless'),
        }.items())

    # 2. Publish the forklift description and TF
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    # 3. Spawn the forklift once the world has loaded
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-world', 'assessment_bay',
                   '-topic', 'robot_description', '-name', 'forklift',
                   '-x', LaunchConfiguration('x'),
                   '-y', LaunchConfiguration('y'),
                   '-z', '0.05',
                   '-Y', LaunchConfiguration('yaw')],
        output='screen')

    # 4. ROS <-> Gazebo topics (cmd_vel, odom, tf, joint_states, fork_cmd, clock)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-2.6'),
        DeclareLaunchArgument('yaw', default_value='-1.5708'),
        DeclareLaunchArgument('drive_type', default_value='diff', description='diff or skid'),
        DeclareLaunchArgument('render_engine', default_value='ogre2'),
        DeclareLaunchArgument('spawn_objects', default_value='true'),
        DeclareLaunchArgument('layout', default_value='fixed'),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('headless', default_value='false'),
        resource_path,
        bay,
        rsp,
        bridge,
        # the bay spawns its objects at 5 s, so add the forklift a little after
        TimerAction(period=7.0, actions=[spawn]),
    ])
