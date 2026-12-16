"""Construct real launch actions without executing drivers or opening USB devices."""
from pathlib import Path
import shutil
from launch import LaunchContext
from launch.actions import RegisterEventHandler
from launch.actions import EmitEvent
from types import SimpleNamespace
import pytest
import yaml

from racecar_bringup import launching

ROOT = Path(__file__).parents[1]


@pytest.fixture(autouse=True)
def graph_uses_mocked_package_environment(monkeypatch):
    # Prefix isolation is covered independently; graph tests construct no processes.
    monkeypatch.setattr(launching, 'verify_active_workspace', lambda: None)


@pytest.mark.parametrize('mode', ['hardware', 'mapping', 'navigation'])
def test_modes_share_one_motor_path_and_two_imus(monkeypatch, tmp_path, mode):
    records = []
    real_node = launching.Node
    def record_node(**kwargs):
        records.append(kwargs)
        return real_node(**kwargs)
    monkeypatch.setattr(launching, 'Node', record_node)
    monkeypatch.setattr(launching, 'get_package_share_directory', lambda name: str(
        ROOT if name == 'racecar_bringup' else ROOT.parent/'navigation2/nav2_bringup'))
    monkeypatch.setattr(launching.tempfile, 'mkdtemp', lambda **kwargs: str(tmp_path/'runtime'))
    (tmp_path/'runtime').mkdir()
    (tmp_path/'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    (tmp_path/'map.yaml').write_text('image: map.pgm\n')
    context = LaunchContext()
    context.launch_configurations.update(
        vehicle_config=str(ROOT/'config/vehicle.yaml'), enable_motors='false',
        enable_zed='false', rviz='false', imu_backend='native', nav2_composition='true', nav2_profile='balanced', map=str(tmp_path/'map.yaml'))
    actions = launching.stack_actions(context, mode)
    assert actions
    assert len([node for node in records if node['executable'] == 'bno055_uart']) == 2
    assert len([node for node in records if node['executable'] == 'command_gate']) == 1
    assert not any(node['package'] in ('ackermann_mux', 'bno055') for node in records)
    assert len([node for node in records if node['executable'] == 'static_frames']) == 1
    assert not any(node.get('executable') == 'python3' for node in records)
    assert len([node for node in records if node['executable'] == 'vesc_driver_node']) == 1
    gate = next(node for node in records if node['executable'] == 'command_gate')
    assert gate['parameters'][0]['enable_motors'] is False
    odom = next(node for node in records if node['executable'] == 'vesc_to_odom_node')
    assert ('odom', 'wheel/odometry') in odom['remappings']
    assert not odom['parameters'][0]['publish_tf']
    ekf = next(node for node in records if node['executable'] == 'ekf_node')
    assert ekf['parameters'][0]['publish_tf']
    assert ekf['parameters'][0]['imu0'] == '/imu0'
    assert ('imu', '/imu0') in gate['remappings']
    assert any(node['package'] == 'slam_toolbox' for node in records) == (mode == 'mapping')
    if mode == 'navigation':
        runtime = yaml.safe_load((tmp_path/'runtime/nav2.yaml').read_text())
        assert runtime['amcl']['ros__parameters']['odom_frame_id'] == 'odom'
        assert runtime['velocity_smoother']['ros__parameters']['max_velocity'][0] == .30


def test_missing_map_fails_before_any_driver_is_executed(monkeypatch):
    context = LaunchContext()
    context.launch_configurations.update(
        vehicle_config=str(ROOT/'config/vehicle.yaml'), enable_motors='false',
        enable_zed='false', rviz='false', imu_backend='native', nav2_composition='true', nav2_profile='balanced', map='/nonexistent/map.yaml')
    monkeypatch.setattr(launching, 'get_package_share_directory', lambda name: str(ROOT))
    with pytest.raises(ValueError, match='Map YAML'):
        launching.stack_actions(context, 'navigation')


@pytest.mark.parametrize('diagnostic', [False, True])
def test_inspection_relaxes_only_sensor_exit_handlers(monkeypatch, diagnostic):
    handlers, records = [], []
    real_exit, real_node = launching.OnProcessExit, launching.Node

    def record_exit(**kwargs):
        handlers.append(kwargs)
        return real_exit(**kwargs)

    def record_node(**kwargs):
        node = real_node(**kwargs)
        records.append((node, kwargs))
        return node

    monkeypatch.setattr(launching, 'OnProcessExit', record_exit)
    monkeypatch.setattr(launching, 'Node', record_node)
    monkeypatch.setattr(launching, 'get_package_share_directory', lambda name: str(ROOT))
    context = LaunchContext()
    context.launch_configurations.update(
        vehicle_config=str(ROOT/'config/vehicle.yaml'), enable_motors='false',
        enable_zed='false', rviz='false', imu_backend='native',
        diagnostic_only='true' if diagnostic else 'false')
    launching.stack_actions(context, 'hardware')
    assert len(records) == 9
    assert len(handlers) == (9 if diagnostic else 8)
    required = []
    for handler in handlers:
        settings = next(settings for node, settings in records
                        if node is handler['target_action'])
        sensor = settings['executable'] in ('sllidar_node', 'bno055_uart')
        if diagnostic and sensor:
            assert handler['on_exit'] is launching.diagnostic_sensor_exit
        else:
            required.append(handler['on_exit'])
    assert required and all(handler is required[0] for handler in required)
    context_before_shutdown_event = SimpleNamespace(is_shutdown=False)
    event = SimpleNamespace(returncode=1)
    assert isinstance(required[0](event, context_before_shutdown_event)[0], EmitEvent)
    assert all(handler(event, context_before_shutdown_event) == [] for handler in required)
    gate = next(settings for _, settings in records if settings['executable'] == 'command_gate')
    assert gate['parameters'][0]['enable_motors'] is False


@pytest.mark.parametrize('mode,motors', [('hardware', 'true'), ('mapping', 'false'),
                                      ('navigation', 'false')])
def test_inspection_rejects_motion_and_other_modes_before_node_creation(monkeypatch, mode, motors):
    def unexpected_node(**kwargs):
        pytest.fail('Inspection guard must reject the request before creating driver nodes')
    monkeypatch.setattr(launching, 'Node', unexpected_node)
    context = LaunchContext()
    context.launch_configurations.update(diagnostic_only='true', enable_motors=motors)
    with pytest.raises(ValueError, match='Diagnostic inspection'):
        launching.stack_actions(context, mode)


def test_inspection_reports_sensor_failure_and_ignores_operator_shutdown(monkeypatch):
    event = SimpleNamespace(returncode=1)
    errors = []
    monkeypatch.setattr(launching, 'get_logger', lambda name: SimpleNamespace(error=errors.append))
    assert launching.diagnostic_sensor_exit(event, SimpleNamespace(is_shutdown=False)) == []
    assert len(errors) == 1 and 'code 1' in errors[0]
    assert launching.diagnostic_sensor_exit(event, SimpleNamespace(is_shutdown=True)) == []
    assert len(errors) == 1


def test_required_exit_ignores_operator_shutdown():
    handler = launching.make_required_process_exit_handler()
    assert handler(SimpleNamespace(returncode=0), SimpleNamespace(is_shutdown=True)) == []


def test_required_exit_latch_is_separate_for_each_launch():
    event, context = SimpleNamespace(returncode=1), SimpleNamespace(is_shutdown=False)
    first, second = (launching.make_required_process_exit_handler() for _ in range(2))
    assert len(first(event, context)) == 1
    assert first(event, context) == []
    assert len(second(event, context)) == 1


def test_source_guard_stops_before_constructing_hardware(monkeypatch):
    def reject():
        raise RuntimeError('old overlay rejected')
    def unexpected_node(**kwargs):
        raise AssertionError('Hardware action constructed before package guard')
    monkeypatch.setattr(launching, 'verify_active_workspace', reject)
    monkeypatch.setattr(launching, 'Node', unexpected_node)
    with pytest.raises(RuntimeError, match='old overlay rejected'):
        launching.stack_actions(LaunchContext(), 'hardware')
