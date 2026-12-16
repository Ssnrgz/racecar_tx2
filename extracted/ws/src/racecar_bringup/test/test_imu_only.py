from pathlib import Path

from launch import LaunchContext
from racecar_bringup import imu_only


ROOT = Path(__file__).parents[1]


def test_imu_only_constructs_no_other_driver_and_preserves_calibration_gate(monkeypatch):
    monkeypatch.setattr(imu_only, 'verify_active_workspace', lambda: None)
    records = []
    real_node = imu_only.Node

    def record(**kwargs):
        records.append(kwargs)
        return real_node(**kwargs)

    monkeypatch.setattr(imu_only, 'Node', record)
    context = LaunchContext()
    context.launch_configurations.update(vehicle_config=str(ROOT/'config/vehicle.yaml'),
                                         port='', publish_raw='true')
    actions = imu_only.imu_actions(context)
    assert len(actions) == len(records) == 2
    assert records[0]['package'] == 'racecar_sensors'
    assert records[0]['executable'] == 'bno055_uart'
    params = records[0]['parameters'][0]
    assert 'B003AGB1' in params['port']
    second = records[1]['parameters'][0]
    assert 'A50285BI' in second['port']
    assert second['frequency'] == 50.0 and second['frame_id'] == 'imu1_link'
    assert records[0]['name'] != records[1]['name']
    for index, spec in enumerate(records):
        assert ('imu', f'/imu{index}') in spec['remappings']
        assert ('imu/raw', f'/imu{index}/raw') in spec['remappings']
    assert ('racecar/imu_status', '/racecar/imu1_status') in records[1]['remappings']
    assert params['baudrate'] == 115200 and params['frequency'] == 100.0
    assert params['timeout_ms'] == params['startup_timeout_ms'] == 100
    assert params['startup_attempts'] == 5 and params['startup_settle_ms'] == 250
    assert params['publish_raw'] and params['min_gyro_calibration'] == 2
    assert params['frame_id'] == 'imu_link'


def test_imu_port_override_does_not_require_other_vehicle_sections(monkeypatch, tmp_path):
    import yaml
    data = yaml.safe_load((ROOT/'config/vehicle.yaml').read_text())
    profile = tmp_path/'imu.yaml'
    profile.write_text(yaml.safe_dump({'imu': data['imu']}))
    monkeypatch.setattr(imu_only, 'verify_active_workspace', lambda: None)
    records = []
    monkeypatch.setattr(imu_only, 'Node', lambda **kwargs: records.append(kwargs))
    context = LaunchContext()
    context.launch_configurations.update(vehicle_config=str(profile),
                                         port='/dev/serial/by-id/sensor', publish_raw='false')
    imu_only.imu_actions(context)
    params = records[0]['parameters'][0]
    assert params['port'] == '/dev/serial/by-id/sensor'
    assert params['publish_raw'] is False
    assert len(records) == 1 and not records[0]['remappings']

def test_duplicate_devices_are_rejected(tmp_path):
    from racecar_bringup.imu_drivers import imu_driver_specs
    import pytest
    uart = tmp_path/'ttyUSB2'
    uart.touch()
    alias = tmp_path/'imu'
    alias.symlink_to(uart)
    with pytest.raises(ValueError, match='different UART'):
        imu_driver_specs({'imu': {'port': str(alias)}, 'imu1': {'port': str(uart)}})


def test_selecting_imu1_keeps_its_port_topic_frame_and_status(monkeypatch):
    monkeypatch.setattr(imu_only, 'verify_active_workspace', lambda: None)
    records = []
    monkeypatch.setattr(imu_only, 'Node', lambda **kwargs: records.append(kwargs))
    context = LaunchContext()
    context.launch_configurations.update(vehicle_config=str(ROOT/'config/vehicle.yaml'),
                                         port='', publish_raw='true', sensor='imu1')
    imu_only.imu_actions(context)
    assert len(records) == 1
    spec = records[0]
    assert 'A50285BI' in spec['parameters'][0]['port']
    assert spec['parameters'][0]['frame_id'] == 'imu1_link'
    assert ('imu', '/imu1') in spec['remappings']
    assert ('racecar/imu_status', '/racecar/imu1_status') in spec['remappings']


def test_selecting_missing_imu1_starts_no_driver(monkeypatch, tmp_path):
    import pytest
    import yaml
    data = yaml.safe_load((ROOT/'config/vehicle.yaml').read_text())
    profile = tmp_path/'single.yaml'
    profile.write_text(yaml.safe_dump({'imu': data['imu']}))
    monkeypatch.setattr(imu_only, 'verify_active_workspace', lambda: None)
    records = []
    monkeypatch.setattr(imu_only, 'Node', lambda **kwargs: records.append(kwargs))
    context = LaunchContext()
    context.launch_configurations.update(vehicle_config=str(profile),
                                         port='', publish_raw='true', sensor='imu1')
    with pytest.raises(ValueError, match='imu1 is not configured'):
        imu_only.imu_actions(context)
    assert records == []
