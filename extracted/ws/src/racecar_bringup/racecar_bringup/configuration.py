"""Validate shared vehicle geometry and derive coherent ROS configurations."""
import copy
import math
from pathlib import Path
import yaml


def load_vehicle(path):
    data = yaml.safe_load(Path(path).read_text())
    geometry, control, vesc = (data[k] for k in ('geometry', 'control', 'vesc'))
    for key in ('wheelbase', 'max_steering', 'front_track', 'body_length', 'body_width'):
        if not math.isfinite(geometry[key]) or geometry[key] <= 0:
            raise ValueError('Invalid geometry.' + key)
    rear = geometry['rear_overhang']
    if (not math.isfinite(rear) or rear <= 0 or
            rear > geometry['body_length'] - geometry['wheelbase']):
        raise ValueError('Rear overhang must fit between body length and wheelbase')
    if geometry['body_width'] <= geometry['front_track']:
        raise ValueError('Body width must include the wheels beyond their centre spacing')
    half_width = geometry['body_width'] / 2
    front = geometry['body_length'] - rear
    geometry['footprint'] = [[-rear, -half_width], [-rear, half_width],
                             [front, half_width], [front, -half_width]]
    if geometry['max_steering'] >= math.pi/2:
        raise ValueError('Steering limit must be less than pi/2')
    for key, value in control.items():
        if not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
            raise ValueError('Invalid control.' + key)
    for key in ('speed_to_erpm_gain', 'steering_angle_to_servo_gain'):
        if not math.isfinite(vesc[key]) or abs(vesc[key]) < 1e-9:
            raise ValueError('Invalid VESC calibration: ' + key)
    for key in ('speed_to_erpm_offset', 'steering_angle_to_servo_offset', 'command_timeout'):
        if not math.isfinite(vesc[key]):
            raise ValueError('Non-finite VESC parameter: ' + key)
    if vesc['command_timeout'] <= 0:
        raise ValueError('VESC command timeout must be positive')
    for angle in (-geometry['max_steering'], geometry['max_steering']):
        servo = vesc['steering_angle_to_servo_offset'] + angle * vesc['steering_angle_to_servo_gain']
        if not 0 <= servo <= 1:
            raise ValueError('Steering range exceeds calibrated servo range')
    points = geometry['footprint']
    if len(points) < 3 or any(len(p) != 2 or not all(math.isfinite(x) for x in p) for p in points):
        raise ValueError('Footprint must contain at least three finite xy points')
    if not (min(p[0] for p in points) < 0 < max(p[0] for p in points)
            and min(p[1] for p in points) < 0 < max(p[1] for p in points)):
        raise ValueError('Footprint must surround the base_link origin')
    if max(p[0] for p in points) < geometry['wheelbase']:
        raise ValueError('Footprint must include the front axle relative to rear-axle base_link')
    for sensor in ('imu', 'lidar', 'zed'):
        if len(data[sensor]['pose']) != 6 or not all(math.isfinite(x) for x in data[sensor]['pose']):
            raise ValueError('Invalid mounting pose for ' + sensor)
    return data


def vesc_parameters(vehicle):
    params = dict(vehicle['vesc'])
    control = vehicle['control']
    gain, offset = params['speed_to_erpm_gain'], params['speed_to_erpm_offset']
    rpm_bounds = [0.0, gain * max(control['max_speed'], control['manual_speed']) + offset,
                  gain * -control['reverse_speed'] + offset]
    params.update(wheelbase=vehicle['geometry']['wheelbase'],
                  odom_frame='odom', base_frame='base_link', publish_tf=False,
                  use_servo_cmd_to_calc_angular_velocity=True,
                  speed_min=min(rpm_bounds), speed_max=max(rpm_bounds),
                  servo_min=0.0, servo_max=1.0)
    return params


def ekf_parameters(imu_topic='/imu'):
    # Wheel longitudinal/lateral velocity and gyro yaw rate. No duplicated pose input.
    return dict(
        use_sim_time=False, frequency=30.0, sensor_timeout=0.2, two_d_mode=True,
        publish_tf=True, print_diagnostics=True,
        map_frame='map', odom_frame='odom', base_link_frame='base_link', world_frame='odom',
        odom0='/wheel/odometry',
        odom0_config=[False, False, False, False, False, False,
                      True, True, False, False, False, False, False, False, False],
        odom0_differential=False, odom0_queue_size=5,
        imu0=imu_topic,
        imu0_config=[False, False, False, False, False, False,
                     False, False, False, False, False, True, False, False, False],
        imu0_differential=False, imu0_relative=False, imu0_queue_size=10,
        imu0_remove_gravitational_acceleration=False)


def navigation_parameters(base, vehicle, share):
    result = copy.deepcopy(base)
    for obj in result.values():
        if isinstance(obj, dict) and 'ros__parameters' in obj:
            obj['ros__parameters']['use_sim_time'] = False
    ctrl = result['controller_server']['ros__parameters']
    ctrl['FollowPath']['desired_linear_vel'] = vehicle['control']['max_speed']
    for name in ('local_costmap', 'global_costmap'):
        params = result[name][name]['ros__parameters']
        params['use_sim_time'] = False
        params['footprint'] = repr(vehicle['geometry']['footprint'])
    planner = result['planner_server']['ros__parameters']['GridBased']
    planner['minimum_turning_radius'] = round(
        vehicle['geometry']['wheelbase'] / math.tan(vehicle['geometry']['max_steering']), 4)
    smooth = result['velocity_smoother']['ros__parameters']
    smooth['max_velocity'][0] = vehicle['control']['max_speed']
    smooth['min_velocity'][0] = 0.0
    smooth['max_accel'][0] = vehicle['control']['acceleration']
    smooth['max_decel'][0] = -vehicle['control']['braking']
    bt = result['bt_navigator']['ros__parameters']
    bt['default_nav_to_pose_bt_xml'] = str(Path(share) / 'behavior_trees/navigate.xml')
    bt['default_nav_through_poses_bt_xml'] = str(Path(share) / 'behavior_trees/through_poses.xml')
    return result


def validate_map(path):
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ValueError('Map YAML does not exist: ' + str(path))
    config = yaml.safe_load(path.read_text())
    image = Path(config['image'])
    if not image.is_absolute():
        image = path.parent / image
    if not image.is_file():
        raise ValueError('Map image does not exist: ' + str(image))
    return str(path)
