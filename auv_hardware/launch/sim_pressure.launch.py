"""Simulated pressure (depth) sensor - see auv_hardware/sim_pressure_sensor.py.

    gz /model/prototype_vehicle/odometry
      -> sim_pressure_sensor -> /sim/pressure  (sensor_msgs/FluidPressure, Pa)
                                /sim/depth     (std_msgs/Float64, m, up positive)
                                /sim/depth/pose (PoseWithCovarianceStamped, EKF-ready)

Started automatically by auv_description/gazebo.launch.py (pressure:=false to
skip). Run on its own only if Gazebo is already up:

    ros2 launch auv_hardware sim_pressure.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Gazebo saatini kullan (/clock)'
    )
    noise_arg = DeclareLaunchArgument(
        'noise_std',
        default_value='0.01',
        description='Derinlik gurultusu std [m]'
    )

    sim_pressure_sensor = Node(
        package='auv_hardware',
        executable='sim_pressure_sensor',
        name='sim_pressure_sensor',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'noise_std': LaunchConfiguration('noise_std'),
            # Bar30 position in base_link [m] - update when it is mounted.
            'sensor_offset': [0.0, 0.0, 0.0],
        }],
    )

    return LaunchDescription([
        use_sim_time_arg,
        noise_arg,
        sim_pressure_sensor,
    ])
