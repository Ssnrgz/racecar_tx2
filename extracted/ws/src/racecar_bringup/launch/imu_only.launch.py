"""Start only the BNO055 driver; no other vehicle hardware is launched."""
from racecar_bringup.imu_only import launch_description


def generate_launch_description():
    return launch_description()
