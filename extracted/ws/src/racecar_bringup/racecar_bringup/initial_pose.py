"""Set a map-frame initial pose after AMCL becomes active; never command motion."""
import argparse
import math
import time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State

from racecar_bringup.waypoints import wait


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw', type=float, help='Radians in map frame')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args=args)[1:])
    if not all(math.isfinite(v) for v in (options.x, options.y, options.yaw)):
        raise SystemExit('Pose values must be finite')
    rclpy.init(args=args)
    node = rclpy.create_node('racecar_initial_pose')
    client = node.create_client(GetState, 'amcl/get_state')
    publisher = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
    try:
        deadline = time.monotonic()+15
        active = False
        while rclpy.ok() and time.monotonic() < deadline:
            if not client.wait_for_service(timeout_sec=.5):
                continue
            future = client.call_async(GetState.Request())
            if wait(node, future, 1) and future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                active = True
                break
        if not active:
            raise RuntimeError('AMCL is not active; verify map and Nav2 startup')
        deadline = time.monotonic()+3
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if publisher.get_subscription_count() == 0:
            raise RuntimeError('No initialpose subscriber discovered')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = options.x, options.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(options.yaw/2), math.cos(options.yaw/2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .25
        msg.pose.covariance[35] = .06854
        for _ in range(3):
            msg.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=.2)
        node.get_logger().info('Initial pose sent; verify map -> odom before sending a goal')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
