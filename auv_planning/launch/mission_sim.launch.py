"""path_follower ve mission dugumlerini ayni ayar dosyasiyla baslatir.

Kullanim:
  ros2 launch auv_planning mission_sim.launch.py
  ros2 launch auv_planning mission_sim.launch.py config:=/tam/yol/baska.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('auv_planning'), 'config', 'mission_test.yaml')
    config = LaunchConfiguration('config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='Gorev ve path_follower ayar dosyasi (YAML)'),

        Node(
            package='auv_planning',
            executable='path_follower',
            name='path_follower',
            parameters=[config],
            output='screen',
        ),

        Node(
            package='auv_planning',
            executable='mission',
            name='mission',
            parameters=[config],
            output='screen',
        ),
    ])
