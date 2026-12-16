"""Inspect full bringup and failure policies without starting vehicle processes."""
from pathlib import Path
from types import SimpleNamespace

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

from racecar_bringup import launching


ROOT = Path(__file__).parents[1]


def test_full_bringup_keeps_required_control_and_independent_sensor_recovery(monkeypatch, tmp_path):
    zed = tmp_path/'zed_wrapper/launch'
    zed.mkdir(parents=True)
    (zed/'zed_camera.launch.py').write_text(
        'from launch import LaunchDescription\n'
        'from launch.actions import DeclareLaunchArgument\n'
        'def generate_launch_description():\n'
        '    return LaunchDescription([DeclareLaunchArgument(name, default_value="false") '
        'for name in ("camera_model", "camera_name", "publish_tf", "publish_map_tf")])\n')
    monkeypatch.setattr(launching, 'verify_active_workspace', lambda: None)
    monkeypatch.setattr(launching, 'get_package_share_directory', lambda name: str(
        ROOT if name == 'racecar_bringup' else zed.parent))
    records, handlers = [], []
    real_node, real_exit = launching.Node, launching.OnProcessExit

    def record_node(**kwargs):
        node = real_node(**kwargs)
        records.append((node, kwargs))
        return node

    def record_exit(**kwargs):
        handlers.append(kwargs)
        return real_exit(**kwargs)

    monkeypatch.setattr(launching, 'Node', record_node)
    monkeypatch.setattr(launching, 'OnProcessExit', record_exit)
    context = LaunchContext()
    defaults = {action.name: perform_substitutions(context, action.default_value)
                for action in launching.launch_description('bringup').entities
                if isinstance(action, DeclareLaunchArgument)}
    assert defaults['enable_motors'] == defaults['enable_zed'] == 'true'
    assert defaults['manual_only'] == 'true'
    assert defaults['imu_backend'] == 'native'
    assert defaults['diagnostic_only'] == defaults['rviz'] == 'false'
    context.launch_configurations.update(defaults)
    actions = launching.stack_actions(context, 'bringup')
    assert len(records) == len(handlers) == 9
    gate = next(params for _, params in records if params['executable'] == 'command_gate')
    assert gate['parameters'][0]['enable_motors'] is True
    assert gate['parameters'][0]['allow_autonomous'] is False
    for handler in handlers:
        settings = next(params for node, params in records if node is handler['target_action'])
        sensor = settings['executable'] in ('bno055_uart', 'sllidar_node')
        if sensor:
            assert settings['respawn'] is True and settings['respawn_delay'] == 3.0
            assert handler['on_exit'] is launching.recovering_sensor_exit
            assert handler['on_exit'](SimpleNamespace(returncode=1),
                                      SimpleNamespace(is_shutdown=False)) == []
        else:
            assert not settings.get('respawn', False)
    core_handlers = [handler['on_exit'] for handler in handlers
                     if handler['on_exit'] is not launching.recovering_sensor_exit]
    assert all(callback is core_handlers[0] for callback in core_handlers)
    assert len(core_handlers[0](SimpleNamespace(returncode=1),
                                SimpleNamespace(is_shutdown=False))) == 1
    include = next(action for action in actions if isinstance(action, IncludeLaunchDescription))
    forwarded = {key: perform_substitutions(context, normalize_to_list_of_substitutions(value))
                 for key, value in include.launch_arguments}
    assert forwarded['camera_model'] == 'zed'
    assert forwarded['publish_tf'] == forwarded['publish_map_tf'] == 'false'


def test_navigation_defaults_to_autonomous_but_mapping_is_manual(monkeypatch):
    monkeypatch.setattr(launching, 'get_package_share_directory', lambda name: str(ROOT))
    context = LaunchContext()
    for mode, expected in [('navigation', 'false'), ('mapping', 'true'), ('hardware', 'true')]:
        declaration = next(a for a in launching.launch_description(mode).entities
                           if isinstance(a, DeclareLaunchArgument) and a.name == 'manual_only')
        assert perform_substitutions(context, declaration.default_value) == expected


def test_recovery_is_silent_after_operator_shutdown(monkeypatch):
    def unexpected_logger(name):
        raise AssertionError('No retry message should appear during operator shutdown')
    monkeypatch.setattr(launching, 'get_logger', unexpected_logger)
    assert launching.recovering_sensor_exit(SimpleNamespace(returncode=0),
                                           SimpleNamespace(is_shutdown=True)) == []
