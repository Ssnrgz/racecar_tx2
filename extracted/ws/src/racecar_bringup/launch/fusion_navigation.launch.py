"""Standalone Dual-Map Nav2 launch (expects fusion_bringup.launch.py to be running).

Dual-Map architecture:
  - /map         (`ss1.yaml`, real 4 outer walls) -> AMCL localization ONLY
  - /costmap_map (`ss1_track.yaml`, drawn lanes/island/bays) -> global & local costmaps

All Nav2 parameters live in `config/nav2_orin_tx2.yaml`.
"""
import os
from pathlib import Path
import shutil
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from racecar_bringup.configuration import validate_map
from racecar_bringup.launching import argument, boolean
from racecar_bringup.package_sources import verify_active_workspace


def default_nav2_config(share):
    share = Path(share).resolve()
    for workspace in share.parents:
        candidate = workspace / 'src/racecar_bringup/config/nav2_orin_tx2.yaml'
        if (workspace / 'STANDALONE.json').is_file() and candidate.is_file():
            return str(candidate)
    return str(share / 'config/nav2_orin_tx2.yaml')


def build_navigation_actions(context):
    verify_active_workspace()

    nav_share = get_package_share_directory('nav2_bringup')
    amcl_map_path = validate_map(argument(context, 'map'))
    costmap_map_path = validate_map(argument(context, 'costmap_map'))

    params_path = Path(argument(context, 'params_file')).expanduser().resolve()
    config = yaml.safe_load(params_path.read_text())

    temp_dir = tempfile.mkdtemp(prefix='racecar-nav2-')
    runtime = Path(temp_dir) / 'nav2_orin_tx2.yaml'
    runtime.write_text(yaml.safe_dump(config, sort_keys=False))

    # Second map_server for drawn virtual lanes/island/bays -> /costmap_map
    costmap_map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='costmap_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'yaml_filename': costmap_map_path,
            'topic_name': '/costmap_map',
            'frame_id': 'map',
        }],
    )
    costmap_map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_costmap_map',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'bond_timeout': 0.0,
            'node_names': ['costmap_map_server'],
        }],
    )

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda ctx: shutil.rmtree(temp_dir, ignore_errors=True),
        )])),
        costmap_map_server,
        costmap_map_lifecycle,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch/bringup_launch.py')),
            launch_arguments={
                'map': amcl_map_path,
                'params_file': str(runtime),
                'use_sim_time': 'false',
                'slam': 'False',
                'autostart': 'true',
                'use_composition': 'True' if boolean(context, 'nav2_composition') else 'False',
                'use_respawn': 'False',
            }.items(),
        ),
    ]

    if boolean(context, 'rviz'):
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(nav_share, 'rviz/nav2_default_view.rviz')],
            parameters=[{'use_sim_time': False}],
        ))

    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('racecar_bringup'))
    args = [
        DeclareLaunchArgument('map', default_value='/home/jetson/racecar_ws/maps/ss1.yaml',
                              description='Real-walls map YAML for AMCL (/map)'),
        DeclareLaunchArgument('costmap_map', default_value='/home/jetson/racecar_ws/maps/ss1_track.yaml',
                              description='Drawn lanes/bays map YAML for costmaps (/costmap_map)'),
        DeclareLaunchArgument('params_file', default_value=default_nav2_config(share),
                              description='Path to Nav2 YAML parameter file'),
        DeclareLaunchArgument('nav2_composition', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=build_navigation_actions)])
