"""Full racecar bringup with 2x BNO055 IMU + LiDAR (rf2o) + wheel odometry EKF fusion.

Runs alongside existing racecar_ws launch files without modifying them:
  - Hardware drivers (VESC, LiDAR, dual BNO055 /imu0 & /imu1, command_gate, static_frames)
  - Static TF: base_link -> imu1_link (both IMUs mounted horizontally)
  - rf2o_laser_odometry: /scan -> /odom_rf2o (publish_tf=False)
  - robot_localization ekf_node: config/ekf_fusion.yaml -> /odometry/filtered + odom->base_link TF
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from racecar_bringup.configuration import load_vehicle, vesc_parameters
from racecar_bringup.imu_drivers import imu_driver_specs
from racecar_bringup.launching import (
    argument,
    boolean,
    make_required_process_exit_handler,
    recovering_sensor_exit,
)
from racecar_bringup.package_sources import verify_active_workspace


def vehicle_profile(share):
    share = Path(share).resolve()
    for workspace in share.parents:
        profile = workspace / 'src/racecar_bringup/config/vehicle.yaml'
        if (workspace / 'STANDALONE.json').is_file() and profile.is_file():
            return str(profile)
    return str(share / 'config/vehicle.yaml')


def build_fusion_actions(context):
    verify_active_workspace()

    share = Path(get_package_share_directory('racecar_bringup'))
    vehicle = load_vehicle(argument(context, 'vehicle_config'))
    motors = boolean(context, 'enable_motors')
    enable_zed = boolean(context, 'enable_zed')
    scan_topic = argument(context, 'scan_topic')
    ekf_config = argument(context, 'ekf_config')
    backend = argument(context, 'imu_backend')

    params = vesc_parameters(vehicle)
    recovery = dict(respawn=True, respawn_delay=3.0)

    # --- VESC & Wheel Odometry (/wheel/odometry, publish_tf=False) ---
    vesc = Node(
        package='vesc_driver',
        executable='vesc_driver_node',
        name='vesc_driver',
        parameters=[params],
        output='screen',
    )
    conversion = Node(
        package='vesc_ackermann',
        executable='ackermann_to_vesc_node',
        name='ackermann_to_vesc_node',
        parameters=[params],
        output='screen',
    )
    odom = Node(
        package='vesc_ackermann',
        executable='vesc_to_odom_node',
        name='vesc_to_odom_node',
        parameters=[params],
        remappings=[('odom', 'wheel/odometry')],
        output='screen',
    )

    # --- LiDAR (/scan) ---
    lidar = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        parameters=[dict(
            channel_type='serial',
            serial_port=vehicle['lidar']['port'],
            serial_baudrate=vehicle['lidar']['baudrate'],
            frame_id='laser',
            inverted=False,
            angle_compensate=True,
            scan_mode=vehicle['lidar']['scan_mode'],
        )],
        output='screen',
        **recovery,
    )

    # --- Dual BNO055 IMUs (/imu0 -> imu_link, /imu1 -> imu1_link) ---
    imus = [Node(**spec, **recovery) for spec in imu_driver_specs(vehicle, backend=backend)]
    primary_topic = '/imu0' if 'imu1' in vehicle else '/imu'

    # --- Static TFs (base_link -> laser, imu_link, zed_camera_link, imu1_link) ---
    frames = Node(
        package='racecar_sensors',
        executable='static_frames',
        name='racecar_static_frames',
        parameters=[dict(
            laser_pose=vehicle['lidar']['pose'],
            imu_pose=vehicle['imu']['pose'],
            zed_pose=vehicle['zed']['pose'],
            enable_zed_frame=enable_zed,
        )],
    )

    imu1_pose = vehicle.get('imu1', {}).get('pose', [-0.05, -0.06, 0.09, 0.0, 0.0, 0.0])
    static_tf_imu1 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_baselink_to_imu1',
        arguments=[
            '--x', str(imu1_pose[0]),
            '--y', str(imu1_pose[1]),
            '--z', str(imu1_pose[2]),
            '--roll', str(imu1_pose[3]),
            '--pitch', str(imu1_pose[4]),
            '--yaw', str(imu1_pose[5]),
            '--frame-id', 'base_link',
            '--child-frame-id', 'imu1_link',
        ],
    )

    # --- C++17 Rear-Body LaserScan Filter (/scan -> /scan_filtered, RPLIDAR yaw=pi) ---
    scan_filter = Node(
        package='racecar_autonomy',
        executable='scan_filter',
        name='scan_back_filter',
        output='screen',
        parameters=[{
            'input_topic': '/scan',
            'output_topic': '/scan_filtered',
            'mask_min_rad': -1.0471975512,  # -60 deg in laser frame (rear of car)
            'mask_max_rad': 1.0471975512,   # +60 deg in laser frame (rear of car)
            'min_valid_range': 0.15,
        }],
        **recovery,
    )

    # --- LiDAR Odometry (rf2o: /scan_filtered -> /odom_rf2o, publish_tf=False) ---
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': scan_topic,
            'odom_topic': '/odom_rf2o',
            'publish_tf': False,
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 10.0,
        }],
        **recovery,
    )

    # --- Multi-sensor EKF (ekf_fusion.yaml: 2x IMU + rf2o + wheel odom) ---
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config],
        output='screen',
    )

    # --- Safety Command Gate ---
    points = vehicle['geometry']['footprint']
    gate_params = dict(
        vehicle['control'],
        wheelbase=vehicle['geometry']['wheelbase'],
        max_steering=vehicle['geometry']['max_steering'],
        enable_motors=motors,
        allow_autonomous=not boolean(context, 'manual_only', default='true'),
        half_width=max(abs(p[1]) for p in points) + 0.05,
        front_extent=max(p[0] for p in points),
        rear_extent=-min(p[0] for p in points),
    )
    gate = Node(
        package='racecar_control',
        executable='command_gate',
        name='racecar_command_gate',
        parameters=[gate_params],
        remappings=[('imu', primary_topic), ('scan', scan_topic)],
        output='screen',
    )

    recoverable_nodes = (lidar, scan_filter, rf2o, *imus)
    nodes = [vesc, conversion, odom, lidar, scan_filter, *imus, frames, static_tf_imu1, rf2o, ekf, gate]
    actions = list(nodes)
    actions.append(LogInfo(
        msg='FUSION BRINGUP: VESC, LiDAR, rf2o (/odom_rf2o), dual BNO055 (/imu0, /imu1), '
            'and multi-sensor EKF (ekf_fusion.yaml) started.'
    ))

    required_exit = make_required_process_exit_handler()
    for node in nodes:
        if node in recoverable_nodes:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=node, on_exit=recovering_sensor_exit)))
        else:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=node, on_exit=required_exit)))

    if enable_zed:
        zed_share = get_package_share_directory('zed_wrapper')
        source = PythonLaunchDescriptionSource(str(Path(zed_share) / 'launch/zed_camera.launch.py'))
        actions.append(IncludeLaunchDescription(
            source,
            launch_arguments={
                'camera_model': vehicle['zed']['model'],
                'camera_name': 'zed',
                'publish_tf': 'false',
                'publish_map_tf': 'false',
            }.items(),
        ))

    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('racecar_bringup'))
    args = [
        DeclareLaunchArgument('vehicle_config', default_value=vehicle_profile(share)),
        DeclareLaunchArgument('ekf_config', default_value=str(share / 'config/ekf_fusion.yaml')),
        DeclareLaunchArgument('scan_topic', default_value='/scan_filtered'),
        DeclareLaunchArgument('manual_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_motors', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_zed', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('imu_backend', default_value='native', choices=['native', 'python']),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=build_fusion_actions)])
