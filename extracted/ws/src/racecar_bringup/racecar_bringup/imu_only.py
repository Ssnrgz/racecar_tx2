"""BNO055-only launch construction: no camera, LiDAR, VESC, EKF or motor commands."""
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from racecar_bringup.imu_drivers import imu_driver_specs
from racecar_bringup.package_sources import verify_active_workspace


def default_profile():
    share = Path(get_package_share_directory('racecar_bringup')).resolve()
    for workspace in share.parents:
        candidate = workspace/'src/racecar_bringup/config/vehicle.yaml'
        if (workspace/'STANDALONE.json').is_file() and candidate.is_file():
            return str(candidate)
    return str(share/'config/vehicle.yaml')


def imu_actions(context):
    verify_active_workspace()
    profile = LaunchConfiguration('vehicle_config').perform(context)
    vehicle = yaml.safe_load(Path(profile).read_text())
    requested_port = LaunchConfiguration('port').perform(context)
    raw = LaunchConfiguration('publish_raw').perform(context)
    if raw not in ('true', 'false'):
        raise ValueError('publish_raw must be true or false')
    sensor = LaunchConfiguration('sensor', default='all').perform(context)
    if sensor not in ('all', 'imu0', 'imu1'):
        raise ValueError('sensor must be all, imu0 or imu1')
    specs = imu_driver_specs(vehicle, primary_port=requested_port, publish_raw=(raw == 'true'))
    if sensor != 'all':
        index = int(sensor[-1])
        if index >= len(specs):
            raise ValueError('imu1 is not configured in vehicle_config')
        specs = [specs[index]]
    return [Node(**spec) for spec in specs]


def launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_config', default_value=default_profile()),
        DeclareLaunchArgument('sensor', default_value='all', choices=['all', 'imu0', 'imu1'],
                              description='Start both IMUs or select one; keep its topic and frame'),
        DeclareLaunchArgument('port', default_value='', description='Optional BNO055 UART override'),
        DeclareLaunchArgument('publish_raw', default_value='true', choices=['true', 'false'],
                              description='Publish raw measurements for each IMU before gyro calibration'),
        OpaqueFunction(function=imu_actions),
    ])
