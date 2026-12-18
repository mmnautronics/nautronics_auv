"""Kapı tespit veri seti kaydı: tüm kapı hattı + aracı rastgele pozlara ışınlayan kayıt.

gate_estimation.launch.py'yi (YOLO + gate node + EKF, autostart) açar, YOLO modeli
yüklensin diye dataset_delay_s bekler, sonra gate_detection_dataset'i başlatır. Kayıt
bitince (araç başlangıç konumuna döner) launch kendiliğinden kapanır.

Gazebo (robosub_2026.world) ayrıca açık olmalı.

Kullanım:
    ros2 launch auv_bringup gate_dataset.launch.py model:=/tam/yol/yeni_model.pt samples:=300

Çıktı: <output_dir>/gate_detections_<tarih>.csv ve .json (varsayılan ~/gate_pnp_logs)

Argümanlar:
    model, conf, use_ekf, use_sim_time   gate_estimation.launch.py'ye aynen geçer
    samples                ışınlama pozu sayısı (200)
    back_ratio             pozların kapının arkasında olan oranı (0.35)
    min_dist, max_dist     kapı merkezine mesafe aralığı, m (1.5, 10.0)
    frames_per_pose        her pozda kaydedilen kare (3)
    seed                   rastgele pozlar için tohum (1); farklı veri için değiştir
    dataset_delay_s        kayda başlamadan önce bekleme, s (12.0)
    output_dir             çıktı klasörü
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def arg(name, kind):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('auv_bringup'), 'launch', 'gate_estimation.launch.py')),
        launch_arguments={
            'model': LaunchConfiguration('model'),
            'conf': LaunchConfiguration('conf'),
            'use_ekf': LaunchConfiguration('use_ekf'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': 'true',
        }.items(),
    )

    dataset = Node(
        package='auv_vision',
        executable='gate_detection_dataset',
        name='gate_detection_dataset',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': arg('use_sim_time', bool),
            'samples': arg('samples', int),
            'back_ratio': arg('back_ratio', float),
            'min_dist': arg('min_dist', float),
            'max_dist': arg('max_dist', float),
            'frames_per_pose': arg('frames_per_pose', int),
            'seed': arg('seed', int),
            'output_dir': LaunchConfiguration('output_dir'),
        }],
    )

    shutdown_when_done = RegisterEventHandler(OnProcessExit(
        target_action=dataset,
        on_exit=[LogInfo(msg='[gate_dataset.launch] Kayıt bitti, kapatılıyor.'),
                 EmitEvent(event=Shutdown(reason='gate_detection_dataset bitti'))]))

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='best.pt'),
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('samples', default_value='200'),
        DeclareLaunchArgument('back_ratio', default_value='0.35'),
        DeclareLaunchArgument('min_dist', default_value='1.5'),
        DeclareLaunchArgument('max_dist', default_value='10.0'),
        DeclareLaunchArgument('frames_per_pose', default_value='3'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('dataset_delay_s', default_value='12.0'),
        DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/gate_pnp_logs')),

        pipeline,
        TimerAction(period=LaunchConfiguration('dataset_delay_s'), actions=[
            LogInfo(msg='[gate_dataset.launch] Veri seti kaydı başlıyor...'),
            dataset,
        ]),
        shutdown_when_done,
    ])
