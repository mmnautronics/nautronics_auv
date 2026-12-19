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


def autostart(node, label, condition):
    configure = EmitEvent(
        event=ChangeState(lifecycle_node_matcher=matches_action(node),
                          transition_id=Transition.TRANSITION_CONFIGURE),
        condition=condition)
    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
            entities=[
                LogInfo(msg=f'[slalom_perception.launch] {label} configure edildi, activate...',
                        condition=condition),
                EmitEvent(
                    event=ChangeState(lifecycle_node_matcher=matches_action(node),
                                      transition_id=Transition.TRANSITION_ACTIVATE),
                    condition=condition),
            ]))
    return [activate, configure]


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('auv_bringup'), 'launch', 'localization.launch.py')),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        condition=IfCondition(LaunchConfiguration('use_ekf')),
    )

    yolo = LifecycleNode(
        package='auv_vision',
        executable='universal_yolo_node',
        name='slalom_yolo_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': use_sim_time,
            'image_topic': LaunchConfiguration('color_topic'),
            'detections_topic': '/slalom/detections',
            'debug_image_topic': '/slalom/yolo_debug',
            'task': 'slalom',
            'model': LaunchConfiguration('model'),
            'model_type': 'bbox',
            'conf': ParameterValue(LaunchConfiguration('conf'), value_type=float),
        }],
    )

    detector = LifecycleNode(
        package='auv_vision',
        executable='slalom_layer_detector',
        name='slalom_layer_detector',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('config'),
            {
                'use_sim_time': use_sim_time,
                'detections_topic': '/slalom/detections',
                'use_depth': ParameterValue(LaunchConfiguration('use_depth'), value_type=bool),
                'depth_topic': LaunchConfiguration('depth_topic'),
                'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                'min_conf': ParameterValue(LaunchConfiguration('conf'), value_type=float),
            },
        ],
    )

    autostart_on = IfCondition(LaunchConfiguration('autostart'))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_depth', default_value='true',
                              description='false: mesafe yalnızca boru boyundan'),
        DeclareLaunchArgument('model', default_value='slalom_yolo26n.pt',
                              description='auv_vision/models altındaki dosya adı ya da tam yol'),
        DeclareLaunchArgument('conf', default_value='0.4'),
        DeclareLaunchArgument('color_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic',
                              default_value='/camera/camera/aligned_depth_to_color/image_raw'),
        DeclareLaunchArgument('camera_info_topic',
                              default_value='/camera/camera/color/camera_info'),
        DeclareLaunchArgument('config', default_value=os.path.join(
            get_package_share_directory('auv_vision'), 'config', 'slalom_layer_detector.yaml')),

        localization,
        yolo,
        detector,
        *autostart(yolo, 'slalom_yolo_node', autostart_on),
        *autostart(detector, 'slalom_layer_detector', autostart_on),
    ])
