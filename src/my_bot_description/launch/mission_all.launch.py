"""
mission_all.launch.py - the whole autonomous run from ONE command.

    ros2 launch my_bot_description mission_all.launch.py
    ros2 launch my_bot_description mission_all.launch.py layout:=random
    ros2 launch my_bot_description mission_all.launch.py rviz:=false checker:=false

Starts, in order, each step waiting for the one before it to be ready:
  1. the teacher's world + the forklift            (forklift_bay.launch.py)
  2. bay_checker - the 0 -> 3 counter, marking only (checker:=true)
  3. map_server + AMCL on the saved empty map       (localization.launch.py)
  4. the initial pose on the start pad, once AMCL is up
  5. Nav2                                           (nav2.launch.py)
  6. RViz                                           (rviz:=true)
  7. object_detector.py, once Nav2 is up
  8. forklift_mission.py, once Nav2 has been ready for a few seconds

The counter's one-line summary can be watched in a second terminal:
    ros2 topic echo /assessment/bay_status
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('my_bot_description')
    L = lambda f: os.path.join(pkg, 'launch', f)
    src = LaunchConfiguration('src_dir')

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(L('forklift_bay.launch.py')),
        launch_arguments={'layout': LaunchConfiguration('layout'),
                          'seed': LaunchConfiguration('seed'),
                          # spawn a little further back so the whole robot,
                          # forks included, sits on the blue start pad
                          'y': '-2.66'}.items())

    checker = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('assessment_bay'), 'launch',
            'bay_checker.launch.py')),
        condition=IfCondition(LaunchConfiguration('checker')))

    # floating "Objects in bay: n / 3" label in Gazebo (display only)
    counter_label = ExecuteProcess(
        cmd=['python3', [src, '/bay_counter_display.py']],
        condition=IfCondition(LaunchConfiguration('checker')),
        output='screen')

    # small always-on-top panel with a "GO MANUAL" button (needs python3-tk)
    control_panel = ExecuteProcess(
        cmd=['python3', [src, '/mission_control.py']],
        condition=IfCondition(LaunchConfiguration('control')),
        output='screen')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(L('localization.launch.py')))

    # wait until AMCL is running, then tell it the robot is on the start pad
    # Keep sending the start-pad pose until AMCL answers on /amcl_pose (it only
    # publishes there once it has accepted a pose).  A single early message is
    # silently dropped if AMCL is not active yet, and then the "map" frame
    # never appears.
    # 0.10 m back from the old spawn point = map +x (the chassis side)
    pose_msg = ('"{header: {frame_id: map}, pose: {pose: {position: {x: 0.06}, '
                'orientation: {w: 1.0}}, '
                'covariance: [0.05,0,0,0,0,0, 0,0.05,0,0,0,0, 0,0,0,0,0,0, '
                '0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}"')
    initial_pose = ExecuteProcess(
        cmd=['bash', '-c',
             'until ros2 node list 2>/dev/null | grep -q "/amcl$"; do sleep 1; done; '
             'until timeout 4 ros2 topic echo --once /amcl_pose >/dev/null 2>&1; do '
             'echo "*** sending start-pad pose to AMCL"; '
             'ros2 topic pub --once /initialpose '
             'geometry_msgs/msg/PoseWithCovarianceStamped ' + pose_msg + ' >/dev/null; '
             'sleep 1; done; '
             'echo "*** initial pose set on the start pad"; '
             'touch /tmp/forklift_pose_set'],
        output='screen')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(L('nav2.launch.py')))

    rviz = ExecuteProcess(
        cmd=['rviz2', '-d', [src, '/rviz/mapping.rviz'],
             '--ros-args', '-p', 'use_sim_time:=true'],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='log')

    wait_nav2 = ('until [ -f /tmp/forklift_pose_set ]; do sleep 1; done; '
                 'until ros2 action list 2>/dev/null | grep -q navigate_to_pose; '
                 'do sleep 1; done; ')
    # a flag left over from an earlier run would let everything start too soon
    clear_flag = ExecuteProcess(cmd=['rm', '-f', '/tmp/forklift_pose_set'])

    detector = ExecuteProcess(
        cmd=['bash', '-c', [wait_nav2,
             'python3 ', src, '/object_detector.py --ros-args -p use_sim_time:=true']],
        output='screen')

    mission = ExecuteProcess(
        cmd=['bash', '-c', [wait_nav2,
             'echo "*** Nav2 is up - starting the mission in 15 s"; sleep 15; ',
             'python3 ', src, '/forklift_mission.py --ros-args ',
             '-p use_sim_time:=true ',
             '-p bay_x:=-4.89 -p bay_y:=0.02 ',
             '-p bay_entry_x:=-3.80 -p bay_entry_y:=-0.05 ',
             '-p bay_done_radius:=1.00 -p target_order:=largest ',
             '-p jaw_wide:=-0.25 -p jaw_grip:=0.08 -p tine_out:=0.345 ',
             '-p home_x:=0.06']],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('layout', default_value='fixed',
                              description='fixed or random object layout'),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('checker', default_value='true',
                              description='start the bay_checker counter'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('control', default_value='true',
                              description='show the GO MANUAL control panel'),
        DeclareLaunchArgument('src_dir', default_value=os.path.expanduser(
            '~/pde4430_ws/src/my_bot_description'),
            description='folder holding object_detector.py and forklift_mission.py'),
        clear_flag,
        world,
        # the forklift is spawned at 7 s; give the world time to settle
        TimerAction(period=12.0, actions=[checker, counter_label, localization, initial_pose]),
        TimerAction(period=20.0, actions=[nav2, rviz]),
        TimerAction(period=25.0, actions=[detector, mission, control_panel]),
    ])
