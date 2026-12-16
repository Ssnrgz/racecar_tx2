#!/usr/bin/env python3
"""Local simulated ROS graph only: no serial devices, VESC, or vehicle connection."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '214'
os.environ['ROS_LOG_DIR'] = str(Path(sys.argv[2]).resolve()/'ros_logs')
import rclpy
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

output = Path(sys.argv[2]).resolve()
output.mkdir(parents=True, exist_ok=True)
rclpy.init()
node = rclpy.create_node('fake_sensors', namespace='/manual_gate_test')
nav = node.create_publisher(Twist, 'cmd_vel', 1)
manual = node.create_publisher(Twist, 'cmd_vel_manual', 1)
imu = node.create_publisher(Imu, 'imu', qos_profile_sensor_data)
scan = node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
odom = node.create_publisher(Odometry, 'odometry/filtered', 1)
samples = []
node.create_subscription(AckermannDriveStamped, 'ackermann_cmd',
                         lambda msg: samples.append(msg.drive.speed), 1)
tf = StaticTransformBroadcaster(node)
transform = TransformStamped()
transform.header.stamp = node.get_clock().now().to_msg()
transform.header.frame_id = 'base_link'
transform.child_frame_id = 'laser'
transform.transform.rotation.w = 1.0
tf.sendTransform(transform)


def pump(duration, send_nav=False, send_manual=False):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        stamp = node.get_clock().now().to_msg()
        if send_nav:
            msg = Twist(); msg.linear.x = 0.2; nav.publish(msg)
        if send_manual:
            msg = Twist(); msg.linear.x = 0.1; manual.publish(msg)
        msg = Imu(); msg.header.stamp = stamp; msg.orientation.w = 1.0; imu.publish(msg)
        msg = Odometry(); msg.header.stamp = stamp; odom.publish(msg)
        msg = LaserScan(); msg.header.stamp = stamp; msg.header.frame_id = 'laser'
        msg.angle_min = 0.0; msg.angle_max = 0.1; msg.angle_increment = 0.1
        msg.range_min = 0.1; msg.range_max = 10.0; msg.ranges = [math.inf]
        scan.publish(msg)
        until = time.monotonic() + 0.025
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.005)


with (output/'gate.log').open('w') as log:
    process = subprocess.Popen([str(Path(sys.argv[1]).resolve()), '--ros-args',
        '-r', '__ns:=/manual_gate_test', '-p', 'enable_motors:=true',
        '-p', 'allow_autonomous:=false'], stdout=log, stderr=subprocess.STDOUT)
    try:
        pump(2)
        assert process.poll() is None and samples and all(v == 0.0 for v in samples)
        assert node.count_subscribers('/manual_gate_test/cmd_vel') == 0
        assert node.count_subscribers('/manual_gate_test/cmd_vel_manual') == 1
        samples.clear(); pump(0.7, send_nav=True)
        assert samples and all(v == 0.0 for v in samples)
        samples.clear(); pump(1, send_nav=True, send_manual=True)
        assert samples and 0.09 <= samples[-1] <= 0.101
        pump(0.7, send_nav=True)
        assert samples[-1] == 0.0
        print('PASS: idle zero, no navigation subscription, navigation ignored, manual motion, '
              'manual timeout stops despite continuing navigation')
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait()
        node.destroy_node()
        rclpy.shutdown()
