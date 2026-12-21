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


def include(name, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('auv_bringup', 'launch', name)),
        launch_arguments=args.items())


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time_param = ParameterValue(use_sim_time, value_type=bool)

    gate_perception = include(
        'gate_estimation.launch.py',
        use_sim_time=use_sim_time,
        use_ekf=LaunchConfiguration('use_ekf'),
        autostart='false',
        model=LaunchConfiguration('model'),
        conf=LaunchConfiguration('conf'),
        image_topic=LaunchConfiguration('image_topic'),
        camera_info_topic=LaunchConfiguration('camera_info_topic'),
    )

    slalom_perception = include(
        'slalom_perception.launch.py',
        use_sim_time=use_sim_time,
        use_ekf='false',
        autostart='false',
        use_depth=LaunchConfiguration('use_depth'),
        model=LaunchConfiguration('slalom_model'),
        conf=LaunchConfiguration('slalom_conf'),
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
        executable='course_mission',
        name='course_mission',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('mission')),
        parameters=[
            LaunchConfiguration('mission_config'),
            {
                'use_sim_time': sim_time_param,
                'side': LaunchConfiguration('side'),
                'transit_dist': ParameterValue(LaunchConfiguration('transit_dist'),
                                               value_type=float),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('bridge', default_value='true'),
        DeclareLaunchArgument('mavlink_url', default_value='udp:127.0.0.1:14551'),
        DeclareLaunchArgument('model', default_value='best.pt'),
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('image_topic', default_value='/camera/front'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/front/camera_info'),
        DeclareLaunchArgument('slalom_model', default_value='slalom_yolo26n.pt'),
        DeclareLaunchArgument('slalom_conf', default_value='0.4'),
        DeclareLaunchArgument('use_depth', default_value='true'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('side', default_value='survey',
                              description='kapıda ve slalomda aynı taraf: survey | sar'),
        DeclareLaunchArgument('transit_dist', default_value='0.0',
                              description='kapıdan sonra slalom aramadan önce ileri git (m)'),
        DeclareLaunchArgument('mission_delay_s', default_value='12.0'),
        DeclareLaunchArgument('mission_config',
                              default_value=share('auv_bt', 'config', 'course_mission.yaml')),
        DeclareLaunchArgument('path_follower_config',
                              default_value=share('auv_planning', 'config', 'path_follower.yaml')),

        pixhawk_bridge,
        gate_perception,
        slalom_perception,
        path_follower,
        rc_output,
        TimerAction(period=LaunchConfiguration('mission_delay_s'), actions=[
            LogInfo(msg='[course_mission.launch] Kapı + slalom görevi başlıyor'),
            mission,
        ]),
    ])
