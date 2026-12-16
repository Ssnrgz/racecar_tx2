"""Sequential map goals with bounded waits and cancellation on failure."""
import argparse
import math
import signal
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import SetBool
import yaml


def load_waypoints(path):
    config = yaml.safe_load(Path(path).read_text())
    if not isinstance(config, dict) or config.get('frame', 'map') != 'map':
        raise ValueError('Waypoints must use the map frame')
    points = config.get('waypoints')
    if not isinstance(points, list) or not points:
        raise ValueError('At least one waypoint is required')
    for point in points:
        if not isinstance(point, dict) or any(key not in point for key in ('x', 'y', 'yaw')):
            raise ValueError('Every waypoint needs x, y and yaw')
        if not all(isinstance(point[k], (int, float)) and math.isfinite(point[k])
                   for k in ('x', 'y', 'yaw')):
            raise ValueError('Coordinates and yaw must be finite numbers')
    return points


def wait(node, future, timeout):
    end = time.monotonic() + timeout
    while rclpy.ok() and not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, end-time.monotonic())))
    return future.done()


def latch_stop(node):
    client = node.create_client(SetBool, 'racecar/stop')
    try:
        if client.wait_for_service(timeout_sec=1.0):
            future = client.call_async(SetBool.Request(data=True))
            wait(node, future, 2.0)
    finally:
        node.destroy_client(client)


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('file', help='YAML with map-frame x, y, yaw goals; yaw in radians')
    parser.add_argument('--timeout', type=float, default=120.0)
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args=args)[1:])
    if not math.isfinite(options.timeout) or options.timeout <= 0:
        raise SystemExit('Timeout must be finite and positive')
    points = load_waypoints(options.file)
    # Keep the ROS context alive while Ctrl+C/SIGTERM cancellation and stop are sent.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous_sigterm = signal.getsignal(signal.SIGTERM)
    def interrupted(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    node = rclpy.create_node('racecar_waypoints')
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    current = None
    failed = False
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('NavigateToPose server unavailable; check localization and Nav2')
        for index, point in enumerate(points, 1):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(point['x']), float(point['y'])
            goal.pose.pose.orientation.z = math.sin(point['yaw']/2)
            goal.pose.pose.orientation.w = math.cos(point['yaw']/2)
            sent = client.send_goal_async(goal)
            if not wait(node, sent, 10.0):
                raise RuntimeError('Goal acceptance timed out')
            current = sent.result()
            if current is None or not current.accepted:
                raise RuntimeError('Goal rejected: ' + str(index))
            node.get_logger().info(f'Hedef {index}/{len(points)} gönderildi')
            result = current.get_result_async()
            if not wait(node, result, options.timeout):
                raise RuntimeError('Goal timed out: ' + str(index))
            if result.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError('Goal did not succeed: ' + str(index))
            current = None
            node.get_logger().info(f'Hedef {index} tamamlandı')
    except (KeyboardInterrupt, Exception) as error:
        failed = True
        node.get_logger().error(str(error) or 'Interrupted')
        if rclpy.ok():
            latch_stop(node)
            if current is not None and current.accepted:
                wait(node, current.cancel_goal_async(), 3.0)
    finally:
        signal.signal(signal.SIGTERM, previous_sigterm)
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)
