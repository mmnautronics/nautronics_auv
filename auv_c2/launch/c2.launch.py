"""Command & Control (K-K) for the competition: foxglove_bridge + c2_bridge.

Runs on the vehicle. The shore laptop opens Lichtblick (or Foxglove), connects
to ws://<vehicle-ip>:8765 over the tether and loads the layout of the
mmnautronics/nautronics_c2_ui repository (layouts/c2_competition.json).

The bridge is locked down for the competition (spec 7.2.2: no commands over
the tether during the mission): the UI may call the /c2/* services only, may
not publish topics and may not read or write parameters.

    ros2 launch auv_c2 c2.launch.py
    ros2 launch auv_c2 c2.launch.py plan_file:=/path/to/plan.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('auv_c2')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('bridge')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
            'address': LaunchConfiguration('address'),
            # services + topic graph only: no client publishing, no parameters
            'capabilities': ['services', 'connectionGraph', 'assets'],
            'service_whitelist': ['^/c2/.*'],
            'client_topic_whitelist': ['^$'],
            'send_buffer_limit': 50000000,
        }],
    )

    c2_bridge = Node(
        package='auv_c2',
        executable='c2_bridge',
        name='c2_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('config'),
            {
                'use_sim_time': use_sim_time,
                'plan_file': LaunchConfiguration('plan_file'),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('bridge', default_value='true',
                              description='start foxglove_bridge'),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('address', default_value='0.0.0.0'),
        DeclareLaunchArgument('config',
                              default_value=os.path.join(share, 'config', 'c2_bridge.yaml')),
        DeclareLaunchArgument('plan_file', default_value='',
                              description='plan prepared before the match (YAML/JSON)'),
        LogInfo(msg=['[auv_c2] K-K köprüsü, use_sim_time=', LaunchConfiguration('use_sim_time')]),
        foxglove_bridge,
        c2_bridge,
    ])
