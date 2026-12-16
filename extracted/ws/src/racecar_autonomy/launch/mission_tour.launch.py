"""Launch the C++17 2-lap stop+park mission_runner node."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def default_mission_config() -> str:
    share = Path(get_package_share_directory('racecar_autonomy')).resolve()
    for workspace in share.parents:
        candidate = workspace / 'src/racecar_autonomy/config/ss1_mission.yaml'
        if candidate.is_file():
            return str(candidate)
    return str(share / 'config/ss1_mission.yaml')


def generate_launch_description() -> LaunchDescription:
    config_arg = DeclareLaunchArgument(
        'mission_config',
        default_value=default_mission_config(),
        description='YAML file with 2-lap stop+park waypoints',
    )

    mission_node = Node(
        package='racecar_autonomy',
        executable='mission_runner',
        name='mission_runner',
        output='screen',
        parameters=[LaunchConfiguration('mission_config')],
    )

    return LaunchDescription([
        config_arg,
        mission_node,
    ])
