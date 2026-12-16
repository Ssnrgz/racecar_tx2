"""Build one independent ROS driver per physical BNO055."""
from pathlib import Path


def imu_driver_specs(vehicle, *, backend='native', primary_port='', publish_raw=False):
    primary = dict(vehicle['imu'])
    if primary_port:
        primary['port'] = primary_port
    dual = 'imu1' in vehicle
    profiles = [primary]
    if dual:
        auxiliary = vehicle['imu1']
        if not auxiliary.get('port'):
            raise ValueError('imu1 requires its own UART port')
        if Path(primary['port']).resolve() == Path(auxiliary['port']).resolve():
            raise ValueError('imu0 and imu1 must use different UART devices')
        profiles.append({**primary, **auxiliary})

    specs = []
    for index, settings in enumerate(profiles):
        frame = 'imu_link' if index == 0 else 'imu1_link'
        topic = f'/imu{index}'
        remaps = [('imu', topic)] if dual else []
        if backend == 'native' or index == 1:
            name = f'bno055_imu{index}' if dual else 'bno055_native'
            if dual:
                remaps.append(('imu/raw', topic + '/raw'))
            if index == 1:
                remaps.append(('racecar/imu_status', '/racecar/imu1_status'))
            params = dict(port=settings['port'], baudrate=settings['baudrate'],
                          frequency=float(settings['frequency']), timeout_ms=settings['timeout_ms'],
                          startup_timeout_ms=settings.get('startup_timeout_ms', 100),
                          startup_settle_ms=250, startup_attempts=5, startup_retry_delay_ms=200,
                          axis_map=settings['axis_map'], axis_sign=settings['axis_sign'],
                          min_gyro_calibration=settings['min_gyro_calibration'],
                          frame_id=frame, publish_raw=publish_raw)
            package, exe = 'racecar_sensors', 'bno055_uart'
        elif backend == 'python':
            # The legacy selectable backend only owns the primary sensor.
            name = 'bno055'
            if dual:
                remaps.append(('imu_raw', topic + '/raw'))
            params = dict(connection_type='uart', uart_port=settings['port'],
                          uart_baudrate=settings['baudrate'], uart_timeout=0.1,
                          data_query_frequency=50, calib_status_frequency=0.1,
                          ros_topic_prefix='', frame_id=frame, operation_mode=0x0C,
                          placement_axis_remap='P2', acc_factor=1000.0/9.80665,
                          mag_factor=16000000.0, gyr_factor=900.0,
                          grav_factor=1000.0/9.80665, set_offsets=False)
            package = exe = 'bno055'
        else:
            raise ValueError('imu_backend must be native or python')
        specs.append(dict(package=package, executable=exe, name=name, parameters=[params],
                          remappings=remaps, output='screen'))
    return specs
