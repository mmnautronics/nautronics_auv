"""

Usage:
    ros2 launch auv_bringup gate_estimation.launch.py model:=gate.pt
    ros2 launch auv_bringup gate_estimation.launch.py use_ekf:=false

to activate yolo node:
    ros2 lifecycle set /universal_yolo_node configure
    ros2 lifecycle set /universal_yolo_node activate


"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('auv_bringup'), 'launch', 'localization.launch.py')),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        condition=IfCondition(LaunchConfiguration('use_ekf')),
    )

    yolo_node = Node(
        package='auv_vision',
        executable='universal_yolo_node',
        name='universal_yolo_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': use_sim_time,
            'image_topic': LaunchConfiguration('image_topic'),
            'detections_topic': '/yolo/detections',
            'task': 'gate',                       # 'none' olursa model yüklenmez
            'model': LaunchConfiguration('model'),
            'model_type': 'bbox',
            'conf': ParameterValue(LaunchConfiguration('conf'), value_type=float),
        }],
    )

    gate_estimation_node = Node(
        package='auv_vision',
        executable='gate_estimation_node',
        name='gate_estimation_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': use_sim_time,
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'odom_frame': 'odom',
            'min_confidence': ParameterValue(LaunchConfiguration('conf'), value_type=float),
        }],
    )

    # PnP doğruluk kaydı (ground truth ile karşılaştırma). record:=true ile açılır.
    gate_pnp_recorder = Node(
        package='auv_vision',
        executable='gate_pnp_recorder',
        name='gate_pnp_recorder',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('record')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'min_confidence': ParameterValue(LaunchConfiguration('conf'), value_type=float),
            'output_dir': LaunchConfiguration('record_dir'),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true',
                              description='localization.launch.py (EKF, odom->base_link TF) başlatılsın mı'),
        DeclareLaunchArgument('model', default_value='best.pt',
                              description='auv_vision/model altındaki model dosyası ya da tam yol'),
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('image_topic', default_value='/camera/front'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/front/camera_info'),
        DeclareLaunchArgument('record', default_value='false',
                              description='gate_pnp_recorder ile CSV kaydı alınsın mı'),
        DeclareLaunchArgument('record_dir', default_value=os.path.expanduser('~/gate_pnp_logs')),

        localization,
        yolo_node,
        gate_estimation_node,
        gate_pnp_recorder,
    ])
