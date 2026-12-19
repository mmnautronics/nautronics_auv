import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def generate_launch_description():
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('auv_description', 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'rviz': 'false',
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_z': LaunchConfiguration('spawn_z'),
            'spawn_yaw': LaunchConfiguration('spawn_yaw'),
        }.items(),
    )

    ardusub = ExecuteProcess(
        cmd=[PathJoinSubstitution([LaunchConfiguration('ardupilot_dir'),
                                   'Tools', 'autotest', 'sim_vehicle.py']),
             '-v', 'ArduSub', '-f', 'vectored_6dof', '--model', 'JSON',
             '--out=udp:127.0.0.1:14551', '--console'],
        cwd=LaunchConfiguration('ardupilot_dir'),
        output='screen',
        condition=IfCondition(LaunchConfiguration('ardusub')),
    )

    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('auv_bringup', 'launch', 'slalom_mission.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'side': LaunchConfiguration('side'),
            'model': LaunchConfiguration('model'),
            'use_depth': LaunchConfiguration('use_depth'),
            'mission': LaunchConfiguration('mission'),
            'mission_delay_s': LaunchConfiguration('mission_delay_s'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('ardupilot_dir', default_value=os.path.expanduser('~/ardupilot')),
        DeclareLaunchArgument('ardusub', default_value='true'),
        DeclareLaunchArgument('side', default_value='survey'),
        DeclareLaunchArgument('model', default_value='slalom_yolo26n.pt'),
        DeclareLaunchArgument('use_depth', default_value='true'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('mission_delay_s', default_value='15.0'),
        DeclareLaunchArgument('stack_delay_s', default_value='20.0'),
        DeclareLaunchArgument('spawn_x', default_value='-4.0'),
        DeclareLaunchArgument('spawn_y', default_value='2.0'),
        DeclareLaunchArgument('spawn_z', default_value='-1.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),

        gazebo,
        TimerAction(period=5.0, actions=[ardusub]),
        TimerAction(period=LaunchConfiguration('stack_delay_s'), actions=[
            LogInfo(msg='[slalom_mission_sim] Hat başlıyor'),
            mission,
        ]),
    ])
