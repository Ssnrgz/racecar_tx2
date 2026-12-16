"""Hold-to-drive keyboard commands in standard Twist units."""
import argparse
import math
import select
import sys
import termios
import time
import tty

from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist

from racecar_bringup.configuration import load_vehicle


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--vehicle-config', default=str(
        Path(get_package_share_directory('racecar_bringup'))/'config/vehicle.yaml'))
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args=args)[1:])
    vehicle = load_vehicle(options.vehicle_config)
    if not sys.stdin.isatty():
        raise SystemExit('Keyboard control requires an interactive terminal')
    rclpy.init(args=args)
    node = rclpy.create_node('racecar_keyboard')
    pub = node.create_publisher(Twist, 'cmd_vel_manual', 1)
    settings = termios.tcgetattr(sys.stdin)
    velocity, steering, stamp, last_publish = 0.0, 0.0, -math.inf, -math.inf
    print('Basılı tut: w ileri, s geri, a sol ileri, d sağ ileri. Boşluk: dur. Ctrl+C: çık.')
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            now = time.monotonic()
            if select.select([sys.stdin], [], [], 0.02)[0]:
                key = sys.stdin.read(1)
                if key == '\x03':
                    break
                if key in ('w', 's', 'a', 'd', ' ', 'x'):
                    velocity = vehicle['control']['manual_speed'] if key in 'wad' else (
                        -vehicle['control']['reverse_speed'] if key == 's' else 0.0)
                    steering = 0.25 if key == 'a' else -0.25 if key == 'd' else 0.0
                    stamp = now
            # Key release is represented by missing key-repeat events.
            if now - stamp <= 0.40 and now - last_publish >= 0.05:
                active = now - stamp <= 0.30
                msg = Twist()
                msg.linear.x = velocity if active else 0.0
                msg.angular.z = (msg.linear.x * math.tan(steering) /
                                 vehicle['geometry']['wheelbase'])
                pub.publish(msg)
                last_publish = now
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        if rclpy.ok():
            pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
