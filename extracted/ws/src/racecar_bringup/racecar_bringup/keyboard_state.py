"""Incremental keyboard setpoints; zero on explicit stop, watchdog downstream."""
import math


class KeyboardState:
    def __init__(self, forward, reverse, steering_limit, wheelbase):
        self.forward = forward
        self.reverse = reverse
        self.steering_limit = steering_limit
        self.wheelbase = wheelbase
        self.speed = 0.0
        self.steering = 0.0

    def key(self, key, now):
        if key == 'w':
            self.speed = min(self.forward, round(self.speed + 0.2, 6))
        elif key == 's':
            self.speed = max(-self.reverse, round(self.speed - 0.2, 6))
        elif key == 'a':
            self.steering = min(self.steering_limit, round(self.steering + 0.15, 6))
        elif key == 'd':
            self.steering = max(-self.steering_limit, round(self.steering - 0.15, 6))
        elif key == 'z':
            self.steering = 0.0
        elif key in ('x', ' ', '\x03'):
            self.speed = self.steering = 0.0

    def command(self, now):
        speed = self.speed
        return speed, speed * math.tan(self.steering) / self.wheelbase
