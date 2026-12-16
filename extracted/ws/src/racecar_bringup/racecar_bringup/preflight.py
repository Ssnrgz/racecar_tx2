"""Read-only configuration/device checks; --live also observes running ROS topics."""
import argparse
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

from racecar_bringup.configuration import load_vehicle


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--vehicle-config', default=str(
        Path(get_package_share_directory('racecar_bringup'))/'config/vehicle.yaml'))
    parser.add_argument('--imu-backend', choices=['native', 'python'], default='native')
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--navigation', action='store_true')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args=args)[1:])
    vehicle = load_vehicle(options.vehicle_config)
    failures = []
    dual = 'imu1' in vehicle
    imu_topics = ['/imu0', '/imu1'] if dual else ['/imu']
    sensor_keys = ['vesc', 'imu', 'lidar']
    if dual:
        sensor_keys.append('imu1')
    for sensor in sensor_keys:
        path = vehicle[sensor]['port']
        okay = os.path.exists(path) and os.access(path, os.R_OK | os.W_OK)
        print(('OK ' if okay else 'FAIL ') + sensor + ': ' + path)
        if not okay:
            failures.append(sensor)
    packages = ['vesc_driver', 'vesc_ackermann', 'sllidar_ros2', 'racecar_control', 'racecar_sensors',
                'robot_localization', 'slam_toolbox', 'nav2_bringup',
                'nav2_smac_planner', 'nav2_regulated_pure_pursuit_controller']
    if options.imu_backend == 'python':
        packages.append('bno055')
    for package in packages:
        try:
            get_package_share_directory(package)
            print('OK package: ' + package)
        except PackageNotFoundError:
            print('FAIL package: ' + package)
            failures.append(package)
    if options.live:
        rclpy.init(args=args)
        node = rclpy.create_node('racecar_preflight')
        tf = Buffer()
        listener = TransformListener(tf, node)
        received = {}
        def record(topic, msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            age = node.get_clock().now().nanoseconds*1e-9 - stamp
            if stamp > 0 and -0.1 <= age <= 0.5:
                received[topic] = time.monotonic()
        for message, topic in [(LaserScan, '/scan'), *((Imu, name) for name in imu_topics),
                               (Odometry, '/wheel/odometry'), (Odometry, '/odometry/filtered')]:
            node.create_subscription(message, topic,
                                     lambda msg, t=topic: record(t, msg), qos_profile_sensor_data)
        try:
            end = time.monotonic() + 5.0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            for topic in ('/scan', *imu_topics, '/wheel/odometry', '/odometry/filtered'):
                okay = time.monotonic() - received.get(topic, -1e9) <= 0.5
                print(('OK ' if okay else 'FAIL ') + topic)
                if not okay:
                    failures.append(topic)
            transforms = [('base_link', 'laser'), ('base_link', 'imu_link'), ('odom', 'base_link')]
            if options.navigation:
                transforms.append(('map', 'odom'))
            for parent, child in transforms:
                okay = tf.can_transform(parent, child, rclpy.time.Time())
                print(('OK TF ' if okay else 'FAIL TF ') + parent + ' -> ' + child)
                if not okay:
                    failures.append(parent + '/' + child)
            count = node.count_publishers('/ackermann_cmd')
            print(f'Ackermann publishers: {count} (expected exactly one)')
            if count != 1:
                failures.append('command publisher count')
        finally:
            node.destroy_node()
            rclpy.shutdown()
    if failures:
        raise SystemExit(1)
