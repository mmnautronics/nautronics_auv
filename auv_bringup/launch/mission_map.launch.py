import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    rviz_config = os.path.join(
        get_package_share_directory('auv_bringup'), 'config', 'mission_map.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/front/camera_info',
                              description='kapı kamerasının camera_info topic\'i'),
        DeclareLaunchArgument('conf', default_value='0.5',
                              description='sayılacak kapı kutularının güven eşiği'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='auv_vision',
            executable='mission_map',
            name='mission_map',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                'min_confidence': ParameterValue(LaunchConfiguration('conf'), value_type=float),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='mission_map_rviz',
            output='log',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
