"""SIMULATION ONLY: the C2 UI on top of the Gazebo + ArduSub SITL stack.

Starts an existing simulation launch from auv_bringup (default: the gate +
slalom course mission) and the C2 with use_sim_time:=true and a demo plan.
Everything the UI shows still comes from the simulated vehicle's own topics;
the C2 marks it as SIMULATION (MissionStatus.simulation, red banner in the
panels, "SIMULASYON" written on the detection snapshot).

Never use this launch file in the competition; use c2.launch.py.

    ros2 launch auv_c2 c2_sim.launch.py
    ros2 launch auv_c2 c2_sim.launch.py sim_launch:=slalom_mission_sim.launch.py mission:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    c2_share = get_package_share_directory('auv_c2')
    bringup_launch = os.path.join(get_package_share_directory('auv_bringup'), 'launch')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_launch, LaunchConfiguration('sim_launch')])),
        launch_arguments={
            'mission': LaunchConfiguration('mission'),
            'ardupilot_dir': LaunchConfiguration('ardupilot_dir'),
        }.items(),
    )

    c2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(c2_share, 'launch', 'c2.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'plan_file': LaunchConfiguration('plan_file'),
            'port': LaunchConfiguration('port'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim_launch', default_value='course_mission_sim.launch.py',
                              description='simulation launch file in auv_bringup/launch'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='start the onboard mission tree of the sim launch'),
        DeclareLaunchArgument('ardupilot_dir', default_value=os.path.expanduser('~/ardupilot')),
        DeclareLaunchArgument('plan_file',
                              default_value=os.path.join(c2_share, 'config', 'sim_plan.yaml')),
        DeclareLaunchArgument('port', default_value='8765'),
        LogInfo(msg='[auv_c2] *** SİMÜLASYON *** K-K arayüzü Gazebo verisiyle çalışıyor'),
        sim,
        c2,
    ])
