"""Launch construction kept out of legacy sensor and motor launch files."""
import math
import os
from pathlib import Path
import shutil
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.logging import get_logger
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from racecar_bringup.configuration import (
    ekf_parameters, load_vehicle, navigation_parameters, validate_map, vesc_parameters)
from racecar_bringup.imu_drivers import imu_driver_specs
from racecar_bringup.package_sources import verify_active_workspace


def argument(context, key):
    return LaunchConfiguration(key).perform(context)


def boolean(context, key, default=None):
    text = LaunchConfiguration(key, default=default).perform(context).lower()
    if text not in ('true', 'false'):
        raise ValueError(key + ' must be true or false')
    return text == 'true'


def diagnostic_sensor_exit(event, context):
    if context.is_shutdown:
        return []
    get_logger('racecar.inspection').error(
        f'Sensor process exited during motor-disabled inspection (code {event.returncode}). '
        'Its topics may have no publisher; inspect topic info and check --live.')
    return []


def recovering_sensor_exit(event, context):
    if context.is_shutdown:
        return []
    get_logger('racecar.bringup').error(
        f'Sensor process exited (code {event.returncode}); retrying in 3 seconds. '
        'Other drivers remain available. Drive commands require fresh IMU, scan and odometry.')
    return []


def make_required_process_exit_handler():
    requested = False

    def on_exit(event, context):
        nonlocal requested
        # Several children can exit before the first Shutdown event is processed.
        # Share one latch across the hardware group, including operator shutdown.
        if requested or context.is_shutdown:
            return []
        requested = True
        return [EmitEvent(event=Shutdown(
            reason=f'Required racecar process exited (code {event.returncode}); stopping bringup'))]

    return on_exit


def hardware_actions(context, diagnostic_only=False, supervised=False):
    vehicle = load_vehicle(argument(context, 'vehicle_config'))
    motors = boolean(context, 'enable_motors')
    if diagnostic_only and motors:
        raise ValueError('Diagnostic inspection requires enable_motors:=false')
    params = vesc_parameters(vehicle)
    vesc = Node(package='vesc_driver', executable='vesc_driver_node', name='vesc_driver',
                parameters=[params], output='screen')
    conversion = Node(package='vesc_ackermann', executable='ackermann_to_vesc_node',
                      name='ackermann_to_vesc_node', parameters=[params], output='screen')
    odom = Node(package='vesc_ackermann', executable='vesc_to_odom_node',
                name='vesc_to_odom_node', parameters=[params],
                remappings=[('odom', 'wheel/odometry')], output='screen')
    recovery = dict(respawn=True, respawn_delay=3.0) if supervised else {}
    lidar = Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
                 parameters=[dict(channel_type='serial', serial_port=vehicle['lidar']['port'],
                                  serial_baudrate=vehicle['lidar']['baudrate'], frame_id='laser',
                                  inverted=False, angle_compensate=True,
                                  scan_mode=vehicle['lidar']['scan_mode'])], output='screen', **recovery)
    backend = argument(context, 'imu_backend')
    imus = [Node(**spec, **recovery) for spec in imu_driver_specs(vehicle, backend=backend)]
    primary_topic = '/imu0' if 'imu1' in vehicle else '/imu'
    frames = Node(package='racecar_sensors', executable='static_frames',
                  name='racecar_static_frames', parameters=[dict(
                      laser_pose=vehicle['lidar']['pose'], imu_pose=vehicle['imu']['pose'],
                      zed_pose=vehicle['zed']['pose'], enable_zed_frame=boolean(context, 'enable_zed'))])
    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
               parameters=[ekf_parameters(primary_topic)], output='screen')
    points = vehicle['geometry']['footprint']
    gate_params = dict(vehicle['control'], wheelbase=vehicle['geometry']['wheelbase'],
                       max_steering=vehicle['geometry']['max_steering'], enable_motors=motors,
                       allow_autonomous=not boolean(context, 'manual_only', default='true'),
                       half_width=max(abs(p[1]) for p in points) + 0.05,
                       front_extent=max(p[0] for p in points),
                       rear_extent=-min(p[0] for p in points))
    gate = Node(package='racecar_control', executable='command_gate',
                name='racecar_command_gate', parameters=[gate_params],
                remappings=[('imu', primary_topic)], output='screen')
    nodes = [vesc, conversion, odom, lidar, *imus, ekf, gate, frames]
    actions = list(nodes)
    if diagnostic_only:
        actions.append(LogInfo(msg='DIAGNOSTIC INSPECTION: drive commands disabled; '
                               'sensor exits are reported while other nodes remain available.'))
    if supervised:
        actions.append(LogInfo(msg='BRINGUP: VESC, LiDAR, BNO055, EKF and TF enabled. '
                               'LiDAR/IMU processes retry after failure; drive commands remain '
                               'blocked until required sensor and TF checks pass.'))
    required_exit = make_required_process_exit_handler()
    for node in nodes:
        if supervised and node in (lidar, *imus):
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=node, on_exit=recovering_sensor_exit)))
            continue
        if diagnostic_only and node in (lidar, *imus):
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=node, on_exit=diagnostic_sensor_exit)))
            continue
        if node in imus[1:]:
            # The auxiliary IMU is not a drive or localization input.
            continue
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=required_exit)))
    if boolean(context, 'enable_zed'):
        zed_share = get_package_share_directory('zed_wrapper')
        source = PythonLaunchDescriptionSource(os.path.join(zed_share, 'launch/zed_camera.launch.py'))
        description = source.get_launch_description(context)
        supported = {item.name for item in description.get_launch_arguments()}
        required = {'publish_tf', 'publish_map_tf', 'camera_model'}
        if not required.issubset(supported):
            raise RuntimeError('Installed ZED wrapper cannot disable TF via launch arguments. '
                               'Keep enable_zed:=false until its version-specific configuration '
                               'disables positional-tracking TF publication.')
        actions += [IncludeLaunchDescription(source, launch_arguments={
                        'camera_model': vehicle['zed']['model'], 'camera_name': 'zed',
                        'publish_tf': 'false', 'publish_map_tf': 'false'}.items())]
    return actions


def stack_actions(context, mode):
    # Stop before creating hardware actions if any old ROS overlay leaked in.
    verify_active_workspace()
    diagnostic_only = boolean(context, 'diagnostic_only', default='false')
    if diagnostic_only and mode != 'hardware':
        raise ValueError('Diagnostic inspection is supported only in hardware mode')
    if diagnostic_only and boolean(context, 'enable_motors'):
        raise ValueError('Diagnostic inspection requires enable_motors:=false')
    share = Path(get_package_share_directory('racecar_bringup'))
    actions = hardware_actions(context, diagnostic_only=diagnostic_only, supervised=(mode == 'bringup'))
    if mode == 'mapping':
        actions.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                            name='slam_toolbox', parameters=[str(share/'config/slam.yaml')],
                            output='screen'))
    if mode == 'navigation':
        map_path = validate_map(argument(context, 'map'))
        vehicle = load_vehicle(argument(context, 'vehicle_config'))
        profile = argument(context, 'nav2_profile')
        if profile not in ('balanced', 'quality'):
            raise ValueError('nav2_profile must be balanced or quality')
        filename = 'nav2.yaml' if profile == 'balanced' else 'nav2_quality.yaml'
        base = yaml.safe_load((share/'config'/filename).read_text())
        generated = navigation_parameters(base, vehicle, share)
        temp_dir = tempfile.mkdtemp(prefix='racecar-nav2-')
        runtime = Path(temp_dir) / 'nav2.yaml'
        runtime.write_text(yaml.safe_dump(generated, sort_keys=False))
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda context: shutil.rmtree(temp_dir, ignore_errors=True))])))
        nav_share = get_package_share_directory('nav2_bringup')
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch/bringup_launch.py')), launch_arguments={
                'map': map_path, 'params_file': str(runtime), 'use_sim_time': 'false',
                'slam': 'False', 'autostart': 'true', 'use_composition': 'True' if boolean(context, 'nav2_composition') else 'False',
                'use_respawn': 'False'}.items()))
    if boolean(context, 'rviz'):
        nav_share = get_package_share_directory('nav2_bringup')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                            arguments=['-d', os.path.join(nav_share, 'rviz/nav2_default_view.rviz')],
                            parameters=[{'use_sim_time': False}]))
    return actions


def launch_description(mode):
    share = get_package_share_directory('racecar_bringup')
    profile = os.path.join(share, 'config/vehicle.yaml')
    if mode == 'bringup':
        for workspace in Path(share).resolve().parents:
            candidate = workspace/'src/racecar_bringup/config/vehicle.yaml'
            if (workspace/'STANDALONE.json').is_file() and candidate.is_file():
                profile = str(candidate)
                break
    args = [DeclareLaunchArgument('vehicle_config', default_value=profile),
            DeclareLaunchArgument('manual_only', default_value='false' if mode == 'navigation' else 'true',
                                 choices=['true', 'false'],
                                 description='Accept only keyboard commands; ignore navigation cmd_vel'),
            DeclareLaunchArgument('enable_motors', default_value='true' if mode == 'bringup' else 'false',
                                 choices=['true', 'false'],
                                 description='Allow motion after vehicle calibration and hardware checks'),
            DeclareLaunchArgument('diagnostic_only', default_value='false', choices=['true', 'false'],
                                 description='Hardware-only inspection; requires disabled drive commands'),
            DeclareLaunchArgument('enable_zed', default_value='true' if mode == 'bringup' else 'false',
                                 choices=['true', 'false'],
                                 description='Start compatible existing ZED wrapper without odometry TF'),
            DeclareLaunchArgument('nav2_profile', default_value='balanced', choices=['balanced', 'quality']),
            DeclareLaunchArgument('imu_backend', default_value='native', choices=['native', 'python']),
            DeclareLaunchArgument('nav2_composition', default_value='true', choices=['true', 'false']),
            DeclareLaunchArgument('rviz', default_value='false', description='Open RViz on the configured display')]
    if mode == 'navigation':
        args.append(DeclareLaunchArgument('map', description='Absolute path to saved map YAML'))
    return LaunchDescription(args + [OpaqueFunction(
        function=lambda context: stack_actions(context, mode))])
