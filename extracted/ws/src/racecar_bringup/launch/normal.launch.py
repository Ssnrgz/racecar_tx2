"""Normal vehicle bringup; drive permission and ZED enabled by default.

Keyboard control runs in a separate interactive terminal. RViz is normally
run on the laptop, so the TX2 does not require desktop-session credentials.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def vehicle_profile(share):
    share = Path(share).resolve()
    for workspace in share.parents:
        profile = workspace/'src/racecar_bringup/config/vehicle.yaml'
        if (workspace/'UNDERLAY.path').is_file() and profile.is_file():
            return str(profile)
    return str(share/'config/vehicle.yaml')


def generate_launch_description():
    share = Path(get_package_share_directory('racecar_bringup'))
    arguments = [
        DeclareLaunchArgument('vehicle_config', default_value=vehicle_profile(share)),
        DeclareLaunchArgument('manual_only', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_motors', default_value='true', choices=['true', 'false'],
                              description='Allow keyboard drive after valid sensor/TF checks'),
        DeclareLaunchArgument('enable_zed', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Run RViz here only when a working display is configured'),
        DeclareLaunchArgument('imu_backend', default_value='native', choices=['native', 'python']),
    ]
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share/'launch/hardware.launch.py')),
        launch_arguments={
            'vehicle_config': LaunchConfiguration('vehicle_config'),
            'manual_only': LaunchConfiguration('manual_only'),
            'enable_motors': LaunchConfiguration('enable_motors'),
            'enable_zed': LaunchConfiguration('enable_zed'),
            'rviz': LaunchConfiguration('rviz'),
            'imu_backend': LaunchConfiguration('imu_backend'),
            'diagnostic_only': 'false',
        }.items())
    return LaunchDescription(arguments + [hardware])
