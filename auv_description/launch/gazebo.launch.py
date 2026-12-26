import os
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def body_offset(x, y, z, yaw, offset, axis):
    """World coordinate `axis` (0 x, 1 y, 2 z) of a point `offset` (base_link
    frame, m) on a vehicle spawned at (x, y, z, yaw)."""
    dx, dy, dz = (str(v) for v in offset)
    if axis == 0:
        return PythonExpression([x, f' + {dx} * __import__("math").cos(', yaw,
                                 f') - {dy} * __import__("math").sin(', yaw, ')'])
    if axis == 1:
        return PythonExpression([y, f' + {dx} * __import__("math").sin(', yaw,
                                 f') + {dy} * __import__("math").cos(', yaw, ')'])
    return PythonExpression([z, f' + {dz}'])


def nvidia_offload_env():
    """Render Gazebo (GUI and camera sensors) on the NVIDIA GPU of a hybrid laptop.

    Without this, PRIME laptops render on the integrated GPU, and the GUI plus
    the vehicle's cameras pull the real-time factor well below 1. GLX (GUI) and
    EGL (sensors) pick their vendor separately. No-op without the NVIDIA driver.
    """
    if not os.path.exists('/proc/driver/nvidia/version'):
        return []
    env = [SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
           SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')]
    egl = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    if os.path.exists(egl):
        env.append(SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', egl))
    return env


def generate_launch_description():
    pkg_name = 'auv_description'
    pkg_share = get_package_share_directory(pkg_name)
    # 1. Dosya Yolları
    xacro_file = os.path.join(pkg_share, 'models', 'prototype_vehicle', 'prototype.urdf.xacro')
    worlds_dir = os.path.join(pkg_share, 'worlds')
    bridge_config_path = os.path.join(pkg_share, 'config', 'bridge.yaml')
    rviz_config_path = os.path.join(pkg_share, 'config', 'rviz_config.rviz')
    torpedo_xacro_file = os.path.join(pkg_share, 'models', 'prototype_vehicle', 'macros', 'torpedo.xacro')
    vehicle_yaml = os.path.join(pkg_share, 'models', 'prototype_vehicle', 'config', 'vehicle_2026.yaml')
    with open(vehicle_yaml) as f:
        torpedo_offsets = [d['xyz'] for d in yaml.safe_load(f)['torpedo_darts']]
    urdf_to_sdf = os.path.join(get_package_prefix(pkg_name), 'lib', pkg_name, 'urdf_to_sdf.py')
    sdf_dir = tempfile.gettempdir()

    thruster_model = LaunchConfiguration('thruster_model')
    battery_voltage = LaunchConfiguration('battery_voltage')
    xacro_args = [' thruster_model:=', thruster_model, ' battery_voltage:=', battery_voltage]

    # 2. Robot Tanımı (Xacro -> URDF), robot_state_publisher icin
    robot_desc_content = ParameterValue(Command(['xacro ', xacro_file] + xacro_args),
                                        value_type=str)
    # Gazebo'ya URDF degil SDF verilir: URDF'in ifade edemedigi fluid added
    # mass ve arac/torpido carpisma maskeleri scripts/urdf_to_sdf.py'de eklenir.
    # Torpidolar 0x2, arac 0x1: birbirine carpmazlar, ikisi de dunyaya carpar.
    vehicle_sdf = Command([urdf_to_sdf, ' ', xacro_file, ' ',
                           os.path.join(sdf_dir, f'prototype_vehicle_{os.getpid()}.sdf'),
                           ' --collide-bitmask 0x1'] + xacro_args)
    torpedo_sdf = [
        Command([urdf_to_sdf, ' ', torpedo_xacro_file, ' ',
                 os.path.join(sdf_dir, f'torpedo_{i}_{os.getpid()}.sdf'),
                 f' --collide-bitmask 0x2 torp_id:={i}'])
        for i in (1, 2)
    ]


    rviz_arg = DeclareLaunchArgument(
        'rviz', 
        default_value='true',
        description='RViz2 ifcond'
    )

    sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Gazebo time'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='robosub_2026.world',
        description=('worlds/ altindaki dosya adi: robosub_2026.world (RoboSub 2026 '
                     'parkuru), teknofest_pool.world, open_water.world')
    )

    dvl_arg = DeclareLaunchArgument(
        'dvl',
        default_value='true',
        description='Simule DVL (auv_hardware/sim_dvl.launch.py) da baslasin'
    )

    pressure_arg = DeclareLaunchArgument(
        'pressure',
        default_value='true',
        description='Simule basinc sensoru (auv_hardware/sim_pressure.launch.py) da baslasin'
    )

    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='false: Gazebo yalnizca sunucu olarak (pencere acilmaz) calisir'
    )

    thruster_model_arg = DeclareLaunchArgument(
        'thruster_model',
        default_value='w30',
        choices=['w30', 't200', 'gz'],
        description=('w30: aracin CubeMars W30 iticileri, olculmus itki/devir/akim tablosu '
                     '(asimetri, motor gecikmesi); t200: Blue Robotics T200 tablosu; '
                     'gz: eski dogrusal gz Thruster (TableThruster plugin derlenmediyse)')
    )

    battery_voltage_arg = DeclareLaunchArgument(
        'battery_voltage',
        default_value='22.2',
        description=('Itici besleme gerilimi (V); 22.2 = 6S nominal. W30 tablosu 16-24 V, '
                     'T200 10-20 V. Calisirken degistirmek icin gz topic '
                     '/model/prototype_vehicle/battery_voltage (gz.msgs.Double)')
    )

    spawn_args = [
        DeclareLaunchArgument('spawn_x', default_value='-9.0'),
        DeclareLaunchArgument('spawn_y', default_value='5.0'),
        DeclareLaunchArgument('spawn_z', default_value='-1.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
    ]
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    use_rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_file = PathJoinSubstitution([worlds_dir, LaunchConfiguration('world')])

    # 3. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc_content,
            'use_sim_time': True
        }]
    )


    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config_path,
        }]
    )


    # 5. Gazebo Simülasyonu
    # Not: GZ_SIM_RESOURCE_PATH artık setup.bash tarafından otomatik ayarlanıyor!
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [
            PythonExpression(["'-r -v 4 ' if '", LaunchConfiguration('gui'),
                              "'.lower() == 'true' else '-s -r -v 4 '"]),
            world_file]}.items(),
    )

    # 6. Spawn (Robotu Yarat)
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-file', vehicle_sdf, '-name', 'prototype_vehicle',
                   '-x', spawn_x, '-y', spawn_y, '-z', spawn_z, '-Y', spawn_yaw],
        output='screen'
    )

    spawn_torpedo1 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', torpedo_sdf[0],
            '-name', 'torpedo_model1',
            '-x', body_offset(spawn_x, spawn_y, spawn_z, spawn_yaw, torpedo_offsets[0], 0),
            '-y', body_offset(spawn_x, spawn_y, spawn_z, spawn_yaw, torpedo_offsets[0], 1),
            '-z', body_offset(spawn_x, spawn_y, spawn_z, spawn_yaw, torpedo_offsets[0], 2),
            '-Y', spawn_yaw
        ],
        output='screen'
    )

    spawn_torpedo2 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', torpedo_sdf[1],
            '-name', 'torpedo_model2',
            '-x', body_offset(spawn_x, spawn_y, spawn_z, spawn_yaw, torpedo_offsets[1], 0),
            '-y', body_offset(spawn_x, spawn_y, spawn_z, spawn_yaw, torpedo_offsets[1], 1),
            '-z', body_offset(spawn_x, spawn_y, spawn_z, spawn_yaw, torpedo_offsets[1], 2),
            '-Y', spawn_yaw
        ],
        output='screen'
    )

    # 7. Simule DVL - gercek A50 + waterlinked_dvl_driver ile ayni topic'ler.
    # Kapatmak icin: dvl:=false
    sim_dvl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('auv_hardware'), 'launch', 'sim_dvl.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('dvl')),
    )

    # 8. Simule basinc sensoru - /sim/pressure (Pa) ve /sim/depth (m).
    # SITL'den bagimsiz. Kapatmak icin: pressure:=false
    sim_pressure = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('auv_hardware'), 'launch', 'sim_pressure.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('pressure')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(use_rviz)
    )
    
    return LaunchDescription([
        # Must come before gz_sim: actions run in order, so environment set
        # after it never reaches the Gazebo processes.
        *nvidia_offload_env(),
        rviz_arg,
        sim_time_arg,
        world_arg,
        dvl_arg,
        pressure_arg,
        gui_arg,
        thruster_model_arg,
        battery_voltage_arg,
        *spawn_args,
        robot_state_publisher,
        ros_gz_bridge,
        gz_sim,
        spawn_entity,
        spawn_torpedo1,
        spawn_torpedo2,
        sim_dvl,
        sim_pressure,
        # rviz_node
    ])
