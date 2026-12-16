import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest
import yaml
from racecar_bringup.configuration import (load_vehicle, navigation_parameters,
                                          ekf_parameters, validate_map, vesc_parameters)

ROOT = Path(__file__).parents[1]


def test_one_wheelbase_controls_motion_odometry_and_planning():
    vehicle = load_vehicle(ROOT/'config/vehicle.yaml')
    assert vehicle['geometry']['wheelbase'] == .33
    assert vesc_parameters(vehicle)['wheelbase'] == .33
    base = yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    out = navigation_parameters(base, vehicle, ROOT)
    assert out['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'] == pytest.approx(
        .33/math.tan(.42), abs=1e-4)
    assert base['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'] == .74


def test_controller_does_not_request_in_place_rotation():
    base = yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    assert not base['controller_server']['ros__parameters']['FollowPath']['use_rotate_to_heading']
    for file in (ROOT/'behavior_trees').glob('*.xml'):
        tree = ET.parse(file)
        assert not list(tree.iter('Spin'))
        assert not list(tree.iter('BackUp'))


def test_all_runtime_nodes_use_wall_time_and_coherent_footprint():
    vehicle = load_vehicle(ROOT/'config/vehicle.yaml')
    base = yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    params = navigation_parameters(base, vehicle, ROOT)
    for obj in params.values():
        if 'ros__parameters' in obj:
            assert obj['ros__parameters']['use_sim_time'] is False
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        assert costmap['use_sim_time'] is False
        assert yaml.safe_load(costmap['footprint']) == vehicle['geometry']['footprint']


def test_ekf_uses_one_imu_and_no_missing_zed_rf2o_inputs():
    params = ekf_parameters()
    assert params['two_d_mode'] and params['publish_tf']
    assert params['world_frame'] == 'odom'
    assert 'imu1' not in params and 'odom1' not in params
    assert params['imu0'] == '/imu'
    assert params['odom0'] == '/wheel/odometry'
    assert len(params['imu0_config']) == len(params['odom0_config']) == 15


def test_map_requires_image_and_resolves_relative_path(tmp_path):
    file = tmp_path/'map.yaml'
    file.write_text('image: map.pgm\n')
    with pytest.raises(ValueError):
        validate_map(file)
    (tmp_path/'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    assert validate_map(file) == str(file.resolve())


def test_bad_servo_calibration_is_rejected(tmp_path):
    vehicle = yaml.safe_load((ROOT/'config/vehicle.yaml').read_text())
    vehicle['vesc']['steering_angle_to_servo_offset'] = 1.
    path = tmp_path/'vehicle.yaml'
    path.write_text(yaml.safe_dump(vehicle))
    with pytest.raises(ValueError):
        load_vehicle(path)


def test_driver_rpm_limits_enforce_shared_speed_limits():
    vehicle = load_vehicle(ROOT/'config/vehicle.yaml')
    motor = vesc_parameters(vehicle)
    assert motor['speed_max'] == pytest.approx(3850.0 * .30)
    assert motor['speed_min'] == pytest.approx(3850.0 * -.15)
    assert motor['speed_min'] < 0 < motor['speed_max']


def test_measured_length_and_track_produce_consistent_body_envelope():
    geometry = load_vehicle(ROOT/'config/vehicle.yaml')['geometry']
    xs = [point[0] for point in geometry['footprint']]
    ys = [point[1] for point in geometry['footprint']]
    assert geometry['wheelbase'] == .33
    assert geometry['front_track'] == .25
    assert max(xs) - min(xs) == pytest.approx(.55)
    # Unmeasured outer width remains provisional; do not equate it to centre spacing.
    assert max(ys) - min(ys) == pytest.approx(.40)
    assert min(xs) == pytest.approx(-.11)
    assert max(xs) == pytest.approx(.44)


@pytest.mark.parametrize('key,value', [('rear_overhang', .23), ('body_width', .25)])
def test_impossible_body_geometry_is_rejected(tmp_path, key, value):
    vehicle = yaml.safe_load((ROOT/'config/vehicle.yaml').read_text())
    vehicle['geometry'][key] = value
    file = tmp_path/'vehicle.yaml'
    file.write_text(yaml.safe_dump(vehicle))
    with pytest.raises(ValueError):
        load_vehicle(file)
