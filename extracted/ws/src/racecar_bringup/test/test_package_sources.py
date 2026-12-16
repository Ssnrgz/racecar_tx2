"""Check package and library isolation without executing vehicle processes."""
from pathlib import Path
import json
import pytest
from racecar_bringup import package_sources

@pytest.fixture
def isolated(monkeypatch, tmp_path):
    workspace = tmp_path/'clean'
    workspace.mkdir()
    old, previous = tmp_path/'old', tmp_path/'previous'
    plan = dict(local_packages=['racecar_bringup', 'sllidar_ros2'], system_packages=['rclcpp'],
                donor_sources_read_only=str(old),
                calibrated_profile_source=str(previous/'src/racecar_bringup/config/vehicle.yaml'))
    (workspace/'STANDALONE.json').write_text(json.dumps(plan))
    prefixes = dict(racecar_bringup=str(workspace/'install/racecar_bringup'),
                    sllidar_ros2=str(workspace/'install/sllidar_ros2'), rclcpp='/opt/ros/humble')
    monkeypatch.setattr(package_sources, 'get_packages_with_prefixes', lambda: dict(prefixes))
    monkeypatch.setattr(package_sources, 'get_package_prefix', lambda name: prefixes[name])
    for key in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'LD_LIBRARY_PATH', 'PYTHONPATH'):
        monkeypatch.delenv(key, raising=False)
    return workspace, old, prefixes

def test_expected_sources_are_accepted(isolated):
    workspace, _, _ = isolated
    package_sources.verify_workspace(workspace)

def test_old_lidar_is_rejected_even_when_bringup_is_new(isolated):
    workspace, old, prefixes = isolated
    prefixes['sllidar_ros2'] = str(old/'install/sllidar_ros2')
    with pytest.raises(RuntimeError, match='sllidar_ros2'):
        package_sources.verify_workspace(workspace)

def test_unrelated_old_plugin_is_also_rejected(isolated):
    workspace, old, prefixes = isolated
    prefixes['some_plugin'] = str(old/'install/some_plugin')
    with pytest.raises(RuntimeError, match='some_plugin'):
        package_sources.verify_workspace(workspace)

def test_old_library_search_path_is_rejected(isolated, monkeypatch):
    workspace, old, _ = isolated
    monkeypatch.setenv('LD_LIBRARY_PATH', str(old/'install/zed_components/lib'))
    with pytest.raises(RuntimeError, match='LD_LIBRARY_PATH'):
        package_sources.verify_workspace(workspace)
