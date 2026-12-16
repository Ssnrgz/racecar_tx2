"""Standard ROS entry point for both IMUs or sensor:=imu0 / sensor:=imu1."""
from racecar_bringup.imu_only import launch_description


def generate_launch_description():
    return launch_description()
