import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_name = 'my_bot_description'
    pkg_share = get_package_share_directory(pkg_name)

    xacro_file = os.path.join(pkg_share, 'urdf', 'fork_bot.urdf.xacro')
    bridge_cfg = os.path.join(pkg_share, 'config', 'forklift_bridge.yaml')

    drive_type = LaunchConfiguration('drive_type')
    world = LaunchConfiguration('world')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' drive_type:=', drive_type]),
        value_type=str)

    # Lets Gazebo resolve package://my_bot_description/meshes/...
    resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.dirname(pkg_share), ':',
               os.environ.get('GZ_SIM_RESOURCE_PATH', '')])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'forklift',
                   '-z', '0.05'],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('drive_type', default_value='diff',
                              description='diff or skid'),
        DeclareLaunchArgument('world', default_value='empty.sdf'),
        resource_path,
        gazebo,
        rsp,
        spawn,
        bridge,
    ])
