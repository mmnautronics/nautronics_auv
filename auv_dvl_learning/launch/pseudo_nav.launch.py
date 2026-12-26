"""DVL'li ve sanal DVL'li iki EKF'yi yan yana calistirip gercek konumla karsilastirir.

auv_bringup'in localization.launch.py'si (DVL'li EKF, TF yayinlar) + pseudo_dvl
+ ikinci EKF (sanal DVL'li, TF yok) + compare_odom.
Araci surmek icin ayrica collect_sim.launch.py calistirilir.
  ros2 launch auv_dvl_learning pseudo_nav.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = {'use_sim_time': True}
    here = get_package_share_directory('auv_dvl_learning')
    bringup = get_package_share_directory('auv_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value='~/dvl_data/model/dvl_model.npz'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'localization.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        Node(package='auv_dvl_learning', executable='pseudo_dvl', output='screen',
             parameters=[sim, {'model_path': LaunchConfiguration('model_path')}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_pseudo_dvl',
             output='screen',
             parameters=[os.path.join(here, 'config', 'ekf_pseudo_dvl.yaml'), sim],
             remappings=[('odometry/filtered', '/pseudo_dvl/filtered')]),
        Node(package='auv_dvl_learning', executable='compare_odom', output='screen',
             parameters=[sim]),
    ])
