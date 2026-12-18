import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch.actions import SetEnvironmentVariable

def generate_launch_description():
    pkg_name = 'auv_description'
    pkg_share = get_package_share_directory(pkg_name)
    # 1. Dosya Yolları
    xacro_file = os.path.join(pkg_share, 'models', 'prototype_vehicle', 'prototype.urdf.xacro')
    worlds_dir = os.path.join(pkg_share, 'worlds')
    bridge_config_path = os.path.join(pkg_share, 'config', 'bridge.yaml')
    rviz_config_path = os.path.join(pkg_share, 'config', 'rviz_config.rviz')
    torpedo_xacro_file = os.path.join(pkg_share, 'models', 'prototype_vehicle', 'macros', 'torpedo.xacro')
    torpedo_desc_1 = Command(['xacro ', torpedo_xacro_file, ' torp_id:=1'])
    torpedo_desc_2 = Command(['xacro ', torpedo_xacro_file, ' torp_id:=2'])
    # 2. Robot Tanımı (Xacro -> URDF)
    robot_desc_content = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)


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
    # VIO IMU Static TF
    imu_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='vio_imu_static_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'prototype_vehicle/base_link/vio_imu'
        ],
        output='screen'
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
        launch_arguments={'gz_args': ['-r -v 4 ', world_file]}.items(),
    )

    # 6. Spawn (Robotu Yarat)
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'prototype_vehicle', '-z', '-1.0', '-x', '-9', '-y', '5'], # Biraz aşağıda doğsun
        output='screen'
    )

    spawn_torpedo1 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', torpedo_desc_1, 
            '-name', 'torpedo_model1',
            '-z', '-1.2', '-x', '-9', '-y', '5.1'
        ],
        output='screen'
    )

    spawn_torpedo2 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', torpedo_desc_2, 
            '-name', 'torpedo_model2',
            '-z', '-1.2', '-x', '-9', '-y', '4.9'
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
        rviz_arg,
        sim_time_arg,
        world_arg,
        dvl_arg,
        pressure_arg,
        robot_state_publisher,
        imu_tf_publisher,
        ros_gz_bridge,
        gz_sim,
        spawn_entity,
        spawn_torpedo1,
        spawn_torpedo2,
        sim_dvl,
        sim_pressure,
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
        SetEnvironmentVariable('GZ_SIM_RENDER_ENGINE', 'ogre2')
        # rviz_node
    ])
