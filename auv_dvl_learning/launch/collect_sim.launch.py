"""Tek kayit alir: kopru + mixer + batarya + rastgele surus + ros2 bag.

Gazebo ve SITL once acik ve arac arm edilmis olmali. Sure dolunca hepsi kapanir.
  ros2 launch auv_dvl_learning collect_sim.launch.py name:=kayit1 seed:=1 start_soc:=0.9
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TOPICS = ['/imu0', '/waterlinked_dvl_driver/velocity_report', '/thrusters/pwm',
          '/battery/status', '/sim/depth/pose', '/odom', '/cmd_vel']


def generate_launch_description():
    data_dir = os.path.expanduser('~/dvl_data')
    os.makedirs(data_dir, exist_ok=True)
    sim = {'use_sim_time': True}

    def number(name, kind):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    excitation = Node(
        package='auv_dvl_learning', executable='excitation', output='screen',
        parameters=[sim, {'seed': number('seed', int), 'duration': number('duration', float),
                          'max_surge': number('max_surge', float),
                          'max_sway': number('max_sway', float),
                          'max_yaw': number('max_yaw', float)}])

    return LaunchDescription([
        DeclareLaunchArgument('name', description='kayit adi, or. kayit1'),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('duration', default_value='600.0', description='[s]'),
        DeclareLaunchArgument('start_soc', default_value='0.8', description='batarya 0..1'),
        DeclareLaunchArgument('max_surge', default_value='0.2'),
        DeclareLaunchArgument('max_sway', default_value='0.2'),
        DeclareLaunchArgument('max_yaw', default_value='0.1'),
        Node(package='auv_hardware', executable='pixhawk_bridge2', output='screen',
             parameters=[sim]),
        Node(package='auv_control', executable='thruster_mixer', output='screen',
             parameters=[sim]),
        Node(package='auv_dvl_learning', executable='sim_battery', output='screen',
             parameters=[sim, {'start_soc': number('start_soc', float)}]),
        excitation,
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o',
                 PathJoinSubstitution([data_dir, LaunchConfiguration('name')]), *TOPICS],
            output='screen'),
        RegisterEventHandler(OnProcessExit(
            target_action=excitation, on_exit=[EmitEvent(event=Shutdown(reason='kayit bitti'))])),
    ])
