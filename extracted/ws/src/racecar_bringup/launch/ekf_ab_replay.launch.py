"""Parallel A/B EKF replay launch: runs BOTH EKF configs simultaneously on the same rosbag.

  - ekf_with_wheel (/odometry/ekf_with_wheel): 2x IMU + rf2o + /wheel/odometry
  - ekf_no_wheel   (/odometry/ekf_no_wheel):   2x IMU + rf2o ONLY

Usage:
  1. Record a bag while driving:
       ros2 bag record -o /home/jetson/ekf_test_bag \
         /wheel/odometry /odom_rf2o /imu0 /imu1 /tf_static /amcl_pose
  2. Replay and compare:
       ros2 launch racecar_bringup ekf_ab_replay.launch.py
       # In another terminal:
       python3 /home/jetson/racecar_ws/tools/analyze_ekf_ab.py
       # In a third terminal:
       ros2 bag play /home/jetson/ekf_test_bag --clock
"""
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def load_ekf_params(yaml_path, use_sim_time=True):
    data = yaml.safe_load(Path(yaml_path).read_text())
    params = dict(data['ekf_filter_node']['ros__parameters'])
    for k in ('process_noise_covariance', 'initial_estimate_covariance'):
        if k in params:
            params[k] = [float(x) for x in params[k]]
    params['use_sim_time'] = use_sim_time
    params['publish_tf'] = False
    return params


def build_nodes(context):
    share = Path(get_package_share_directory('racecar_bringup'))
    use_sim_time = context.launch_configurations.get('use_sim_time', 'true').lower() == 'true'

    params_with = load_ekf_params(share / 'config/ekf_fusion.yaml', use_sim_time=use_sim_time)
    params_without = load_ekf_params(share / 'config/ekf_no_wheel.yaml', use_sim_time=use_sim_time)

    # Publish static TFs so ekf_node always has base_link -> imu_link & imu1_link during bag replay
    tf_imu0 = Node(
        package='tf2_ros', executable='static_transform_publisher', name='ab_tf_imu0',
        arguments=['--x', '-0.1', '--y', '0.04', '--z', '0.1',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
    )
    tf_imu1 = Node(
        package='tf2_ros', executable='static_transform_publisher', name='ab_tf_imu1',
        arguments=['--x', '-0.05', '--y', '-0.06', '--z', '0.09',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu1_link'],
    )

    ekf_with = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_with_wheel',
        parameters=[params_with],
        remappings=[('odometry/filtered', '/odometry/ekf_with_wheel')],
        output='screen',
    )
    ekf_without = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_no_wheel',
        parameters=[params_without],
        remappings=[('odometry/filtered', '/odometry/ekf_no_wheel')],
        output='screen',
    )
    return [tf_imu0, tf_imu1, ekf_with, ekf_without]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=build_nodes),
    ])
