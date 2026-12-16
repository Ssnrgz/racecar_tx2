"""Start all vehicle drivers; retain sensor visibility during bounded-rate retries."""
from racecar_bringup.launching import launch_description


def generate_launch_description():
    return launch_description('bringup')
