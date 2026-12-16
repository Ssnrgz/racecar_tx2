"""Launch C++17 circuit_runner with the 7-waypoint saitv1 circuit configuration."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('racecar_autonomy'))
    default_cfg = str(share / 'config' / 'saitv1_circuit.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=default_cfg,
                              description='Path to circuit_runner YAML parameters'),
        DeclareLaunchArgument('loop', default_value='true', choices=['true', 'false'],
                              description='Continuously loop through the circuit'),
        DeclareLaunchArgument('auto_start', default_value='false', choices=['true', 'false'],
                              description='Start lapping automatically after launch'),
        DeclareLaunchArgument('advance_radius_m', default_value='0.65',
                              description='Distance (m) to smoothly pre-advance to next waypoint'),
        Node(
            package='racecar_autonomy',
            executable='circuit_runner',
            name='circuit_runner',
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {
                    'loop': LaunchConfiguration('loop'),
                    'auto_start': LaunchConfiguration('auto_start'),
                    'advance_radius_m': LaunchConfiguration('advance_radius_m'),
                },
            ],
        ),
    ])
