"""Mapping launch: fusion_bringup (2x IMU + rf2o + wheel EKF) + async slam_toolbox."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('racecar_bringup'))
    nav_share = Path(get_package_share_directory('nav2_bringup'))

    args = [
        DeclareLaunchArgument('enable_motors', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_zed', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('imu_backend', default_value='native', choices=['native', 'python']),
        DeclareLaunchArgument('slam_config', default_value=str(share / 'config/slam.yaml')),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/fusion_bringup.launch.py')),
        launch_arguments={
            'enable_motors': LaunchConfiguration('enable_motors'),
            'enable_zed': LaunchConfiguration('enable_zed'),
            'imu_backend': LaunchConfiguration('imu_backend'),
            'manual_only': 'true',
        }.items(),
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[LaunchConfiguration('slam_config')],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', str(nav_share / 'rviz/nav2_default_view.rviz')],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(args + [bringup, slam, rviz])
