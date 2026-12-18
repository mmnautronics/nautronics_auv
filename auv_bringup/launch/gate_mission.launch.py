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
        PythonLaunchDescriptionSource(share('auv_bringup', 'launch', 'gate_estimation.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_ekf': LaunchConfiguration('use_ekf'),
            'autostart': 'false',
            'model': LaunchConfiguration('model'),
            'conf': LaunchConfiguration('conf'),
            'image_topic': LaunchConfiguration('image_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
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
        executable='gate_mission',
        name='gate_mission',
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
                'approach_dist': ParameterValue(LaunchConfiguration('approach_dist'),
                                                value_type=float),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Gerçek araçta false'),
        DeclareLaunchArgument('use_ekf', default_value='true',
                              description='localization.launch.py (EKF) başlatılsın mı'),
        DeclareLaunchArgument('bridge', default_value='true',
                              description='pixhawk_bridge2 (MAVLink <-> ROS) başlatılsın mı'),
        DeclareLaunchArgument('mavlink_url', default_value='udp:127.0.0.1:14551',
                              description='SITL: udp:127.0.0.1:14551, araç: ör. /dev/ttyACM0'),
        DeclareLaunchArgument('model', default_value='best.pt'),
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('image_topic', default_value='/camera/front'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/front/camera_info'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='false: sadece hat (algılama + path_follower), BT yok'),
        DeclareLaunchArgument('side', default_value='survey',
                              description='survey | sar | center (önden bakışa göre)'),
        DeclareLaunchArgument('search_depth', default_value='-1.0',
                              description='Arama ve geçiş derinliği, odom z (m)'),
        DeclareLaunchArgument('approach_dist', default_value='3.5',
                              description='Ön noktanın kapıya uzaklığı (m)'),
        DeclareLaunchArgument('mission_delay_s', default_value='12.0',
                              description='Görev BT başlamadan önce bekleme (s)'),
        DeclareLaunchArgument('mission_config',
                              default_value=share('auv_bt', 'config', 'gate_mission.yaml')),
        DeclareLaunchArgument('path_follower_config',
                              default_value=share('auv_planning', 'config', 'path_follower.yaml')),

        pixhawk_bridge,
        perception,
        path_follower,
        rc_output,
        TimerAction(period=LaunchConfiguration('mission_delay_s'), actions=[
            LogInfo(msg='[gate_mission.launch] Kapı görevi başlıyor'),
            mission,
        ]),
    ])
