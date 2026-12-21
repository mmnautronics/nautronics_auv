import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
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


def arg_value(name, value_type=float):
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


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
            'odom_frame': LaunchConfiguration('odom_frame'),
            'min_confidence': conf,
            'max_reproj_rmse_px': arg_value('max_reproj_rmse_px'),
            'min_parts': arg_value('min_parts', int),
            'face_offset_m': arg_value('face_offset_m'),
            'sigma_min_px': arg_value('sigma_min_px'),
            'meas_cov_scale': arg_value('meas_cov_scale'),
            'kf_q': arg_value('kf_q'),
            'kf_q_yaw': arg_value('kf_q_yaw'),
            'kf_gate_chi2': arg_value('kf_gate_chi2'),
            'kf_max_rejects': arg_value('kf_max_rejects', int),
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
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('face_offset_m', default_value='0.0381',
                              description='Boru ekseni -> görünen yüzey (yarım boru kalınlığı)'),
        DeclareLaunchArgument('sigma_min_px', default_value='1.0',
                              description='PnP kovaryansı için en küçük piksel gürültüsü'),
        DeclareLaunchArgument('meas_cov_scale', default_value='4.0',
                              description='Ölçüm kovaryansı çarpanı'),
        DeclareLaunchArgument('kf_q', default_value='0.0001',
                              description='KF konum süreç gürültüsü (m^2/s), odom kayması'),
        DeclareLaunchArgument('kf_q_yaw', default_value='0.0001',
                              description='KF yaw süreç gürültüsü (rad^2/s)'),
        DeclareLaunchArgument('kf_gate_chi2', default_value='18.47',
                              description='Aykırı ölçüm eşiği (chi-kare, 4 serbestlik)'),
        DeclareLaunchArgument('kf_max_rejects', default_value='10',
                              description='Bu kadar tutarlı reddedilen ölçümde yeniden başlat'),
        DeclareLaunchArgument('image_topic', default_value='/camera/front'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/front/camera_info'),

        localization,
        yolo_node,
        gate_estimation_node,
        *autostart(yolo_node, 'YOLO'),
        *autostart(gate_estimation_node, 'gate_estimation_node'),
    ])
