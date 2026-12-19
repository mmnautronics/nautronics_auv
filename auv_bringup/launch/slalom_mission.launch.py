import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time_param = ParameterValue(use_sim_time, value_type=bool)

    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share('auv_bringup', 'launch', 'slalom_perception.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_ekf': LaunchConfiguration('use_ekf'),
            'autostart': 'false',
            'use_depth': LaunchConfiguration('use_depth'),
            'model': LaunchConfiguration('model'),
            'conf': LaunchConfiguration('conf'),
        }.items(),
    )

    pixhawk_bridge = Node(
        package='auv_hardware',
        executable='pixhawk_bridge2',
        name='pixhawk_bridge_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('bridge')),
        parameters=[{
            'use_sim_time': sim_time_param,
            'mavlink_url': LaunchConfiguration('mavlink_url'),
        }],
    )

    path_follower = Node(
        package='auv_planning',
        executable='path_follower',
        name='path_follower',
        output='screen',
        emulate_tty=True,
        parameters=[LaunchConfiguration('path_follower_config'),
                    {'use_sim_time': sim_time_param}],
    )

    rc_output = Node(
        package='auv_control',
        executable='rc_output',
        name='rc_output',
        output='screen',
        parameters=[share('auv_control', 'config', 'motion_control.yaml'),
                    {'use_sim_time': sim_time_param}],
    )

    mission = Node(
        package='auv_bt',
        executable='slalom_mission',
        name='slalom_mission',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('mission')),
        parameters=[
            LaunchConfiguration('mission_config'),
            {
                'use_sim_time': sim_time_param,
                'side': LaunchConfiguration('side'),
                'search_depth': ParameterValue(LaunchConfiguration('search_depth'),
                                               value_type=float),
                'pass_depth': ParameterValue(LaunchConfiguration('search_depth'),
                                             value_type=float),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('bridge', default_value='true'),
        DeclareLaunchArgument('mavlink_url', default_value='udp:127.0.0.1:14551'),
        DeclareLaunchArgument('use_depth', default_value='true'),
        DeclareLaunchArgument('model', default_value='slalom_yolo26n.pt'),
        DeclareLaunchArgument('conf', default_value='0.4'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('side', default_value='survey',
                              description='survey: kırmızı sağda (soldan), sar: kırmızı solda'),
        DeclareLaunchArgument('search_depth', default_value='-1.0'),
        DeclareLaunchArgument('mission_delay_s', default_value='12.0'),
        DeclareLaunchArgument('mission_config',
                              default_value=share('auv_bt', 'config', 'slalom_mission.yaml')),
        DeclareLaunchArgument('path_follower_config',
                              default_value=share('auv_planning', 'config', 'path_follower.yaml')),

        pixhawk_bridge,
        perception,
        path_follower,
        rc_output,
        TimerAction(period=LaunchConfiguration('mission_delay_s'), actions=[
            LogInfo(msg='[slalom_mission.launch] Slalom görevi başlıyor'),
            mission,
        ]),
    ])
