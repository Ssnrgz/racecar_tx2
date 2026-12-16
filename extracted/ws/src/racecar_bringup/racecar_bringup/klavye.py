"""Incremental keyboard driving; retain setpoint until space/x or program exit."""
import argparse
from pathlib import Path
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist

from racecar_bringup.configuration import load_vehicle
from racecar_bringup.keyboard_state import KeyboardState


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--vehicle-config', default=str(
        Path(get_package_share_directory('racecar_bringup')) / 'config/vehicle.yaml'))
    options = parser.parse_args(rclpy.utilities.remove_ros_args(args=args)[1:])
    vehicle = load_vehicle(options.vehicle_config)
    if not sys.stdin.isatty():
        raise SystemExit('Klavye için etkileşimli terminal gerekli (docker exec -it).')
    state = KeyboardState(vehicle['control']['manual_speed'],
                          vehicle['control']['reverse_speed'],
                          vehicle['geometry']['max_steering'],
                          vehicle['geometry']['wheelbase'])
    # Let Python deliver Ctrl+C before destroying ROS, so finally can send zero.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('racecar_klavye')
    publisher = node.create_publisher(Twist, 'cmd_vel_manual', 1)
    settings = termios.tcgetattr(sys.stdin)
    print('w/s: hız ±0.20 m/s; a/d: açı ±0.15 rad; z: direksiyon düz.', flush=True)
    print('Komut tuş bırakılınca DEVAM EDER. x veya boşluk: sıfırla/dur. Ctrl+C: çık.', flush=True)
    print(f'Sınırlar: ileri {state.forward:.2f}, geri {state.reverse:.2f} m/s; '
          f'direksiyon ±{state.steering_limit:.2f} rad. Başlangıç hızı 0.', flush=True)
    print('Başka klavye/teleop kapalı olmalı. e tuşu kullanılmaz.', flush=True)
    print('Bu araçta 0.20/0.40 m/s, doğrulanan 1800 ERPM eşiğinin altında kalır; '
          'hız otomatik yükseltilmez.', flush=True)
    next_publish = 0.0
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            now = time.monotonic()
            if select.select([sys.stdin], [], [], 0.01)[0]:
                key = sys.stdin.read(1)
                if not key or key == '\x03':
                    break
                state.key(key, time.monotonic())
                if key in ('x', ' '):
                    # Stop immediately; subsequent heartbeat messages remain zero.
                    publisher.publish(Twist())
                if key in ('w', 's', 'a', 'd', 'z', 'x', ' '):
                    print(f'\rSeçilen hız: {state.speed:+.2f} m/s | açı: '
                          f'{state.steering:+.2f} rad | BOŞLUK: DUR   ',
                          end='', flush=True)
            now = time.monotonic()
            if now >= next_publish:
                msg = Twist()
                msg.linear.x, msg.angular.z = state.command(now)
                publisher.publish(msg)
                next_publish = now + 0.05
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        if rclpy.ok():
            publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print('\nKlavye kapandı.', flush=True)
