import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def autostart(node, label):
    condition = IfCondition(LaunchConfiguration('autostart'))
    configure = EmitEvent(
        event=ChangeState(lifecycle_node_matcher=matches_action(node),
                          transition_id=Transition.TRANSITION_CONFIGURE),
        condition=condition)
    activate_on_inactive = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
            entities=[
                LogInfo(msg=f'[gate_estimation.launch] {label} configure edildi, activate...'),
                EmitEvent(
                    event=ChangeState(lifecycle_node_matcher=matches_action(node),
                                      transition_id=Transition.TRANSITION_ACTIVATE),
                    condition=condition),
            ]))
    return [activate_on_inactive, configure]


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    conf = ParameterValue(LaunchConfiguration('conf'), value_type=float)

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('auv_bringup'), 'launch', 'localization.launch.py')),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        condition=IfCondition(LaunchConfiguration('use_ekf')),
    )

    yolo_node = LifecycleNode(
        package='auv_vision',
        executable='universal_yolo_node',
        name='universal_yolo_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': use_sim_time,
            'image_topic': LaunchConfiguration('image_topic'),
            'detections_topic': '/yolo/detections',
            'task': 'gate',
            'model': LaunchConfiguration('model'),
            'model_type': 'bbox',
            'conf': conf,
        }],
    )

    gate_estimation_node = LifecycleNode(
        package='auv_vision',
        executable='gate_estimation_node',
        name='gate_estimation_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': use_sim_time,
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'odom_frame': 'odom',
            'min_confidence': conf,
            'max_reproj_rmse_px': ParameterValue(LaunchConfiguration('max_reproj_rmse_px'),
                                                 value_type=float),
            'min_parts': ParameterValue(LaunchConfiguration('min_parts'), value_type=int),
        }],
    )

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
            'min_confidence': conf,
            'output_dir': LaunchConfiguration('record_dir'),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true',
                              description='localization.launch.py (EKF, odom->base_link TF)'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Lifecycle node\'ları kendiliğinden configure+activate'),
        DeclareLaunchArgument('model', default_value='best.pt',
                              description='auv_vision/models altındaki dosya adı ya da tam yol'),
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('max_reproj_rmse_px', default_value='10.0'),
        DeclareLaunchArgument('min_parts', default_value='2'),
        DeclareLaunchArgument('image_topic', default_value='/camera/front'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/front/camera_info'),
        DeclareLaunchArgument('record', default_value='false',
                              description='gate_pnp_recorder ile CSV kaydı alınsın mı'),
        DeclareLaunchArgument('record_dir', default_value=os.path.expanduser('~/gate_pnp_logs')),

        localization,
        yolo_node,
        gate_estimation_node,
        gate_pnp_recorder,
        *autostart(yolo_node, 'YOLO'),
        *autostart(gate_estimation_node, 'gate_estimation_node'),
    ])
