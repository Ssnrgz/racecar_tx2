"""Latch the native gate and request cancellation of all current Nav2 goals."""
import argparse
import rclpy
from action_msgs.srv import CancelGoal
from std_srvs.srv import SetBool
from racecar_bringup.waypoints import wait


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--release', action='store_true')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args=args)[1:])
    rclpy.init(args=args)
    node = rclpy.create_node('racecar_stop_request')
    try:
        gate = node.create_client(SetBool, 'racecar/stop')
        if not gate.wait_for_service(timeout_sec=3):
            raise RuntimeError('Command gate service unavailable; stop was not acknowledged')
        result = gate.call_async(SetBool.Request(data=not options.release))
        if not wait(node, result, 3) or not result.result().success:
            raise RuntimeError('Command gate did not acknowledge the request')
        if options.release:
            node.get_logger().warn('Gate released; any new navigation or manual command may move the car')
            return
        client = node.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        if client.wait_for_service(timeout_sec=1):
            # Zero UUID and zero stamp request cancellation of all goals.
            future = client.call_async(CancelGoal.Request())
            if not wait(node, future, 3) or future.result().return_code != CancelGoal.Response.ERROR_NONE:
                raise RuntimeError('Gate is stopped, but navigation cancellation was not acknowledged')
        node.get_logger().info('Gate stop latched; cancellation requested if Nav2 is running')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
