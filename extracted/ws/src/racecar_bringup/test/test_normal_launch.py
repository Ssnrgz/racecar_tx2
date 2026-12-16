"""Validate normal-launch defaults without starting vehicle processes."""
import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions


def load_normal():
    path = Path(__file__).parents[1]/'launch/normal.launch.py'
    spec = importlib.util.spec_from_file_location('racecar_normal_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_normal_uses_prepared_vehicle_and_forwards_operator_options(monkeypatch, tmp_path):
    module = load_normal()
    workspace = tmp_path/'ws'
    share = workspace/'install/racecar_bringup/share/racecar_bringup'
    share.mkdir(parents=True)
    profile = workspace/'src/racecar_bringup/config/vehicle.yaml'
    profile.parent.mkdir(parents=True)
    profile.write_text('geometry: {}')
    (workspace/'UNDERLAY.path').write_text('/original/workspace')
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: str(share))
    description = module.generate_launch_description()
    context = LaunchContext()
    defaults = {a.name: perform_substitutions(context, a.default_value)
                for a in description.entities if isinstance(a, DeclareLaunchArgument)}
    assert defaults == dict(vehicle_config=str(profile), enable_motors='true',
                           enable_zed='true', rviz='false', imu_backend='native', manual_only='true')
    context.launch_configurations.update(defaults)
    include = next(a for a in description.entities if isinstance(a, IncludeLaunchDescription))

    def forwarded():
        return {k: perform_substitutions(context, normalize_to_list_of_substitutions(v))
                for k, v in include.launch_arguments}

    assert forwarded()['vehicle_config'] == str(profile)
    assert forwarded()['diagnostic_only'] == 'false'
    assert forwarded()['enable_motors'] == 'true'
    assert forwarded()['manual_only'] == 'true'
    context.launch_configurations['enable_motors'] = 'false'
    assert forwarded()['enable_motors'] == 'false'


def test_normal_falls_back_to_installed_profile_without_prepared_workspace(tmp_path):
    share = tmp_path/'share/racecar_bringup'
    share.mkdir(parents=True)
    assert load_normal().vehicle_profile(share) == str(share/'config/vehicle.yaml')
