from glob import glob
from setuptools import setup

setup(
    name='racecar_bringup', version='0.2.0', packages=['racecar_bringup'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/racecar_bringup']),
        ('share/racecar_bringup', ['package.xml', 'README.md']),
        ('share/racecar_bringup/launch', glob('launch/*.launch.py')),
        ('share/racecar_bringup/config', glob('config/*.yaml')),
        ('share/racecar_bringup/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True, maintainer='Racecar team', maintainer_email='racecar@example.invalid',
    description='Ackermann mapping and navigation with a single guarded command path',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'initial_pose = racecar_bringup.initial_pose:main',
        'stop = racecar_bringup.stop:main',
        'keyboard = racecar_bringup.keyboard:main',
        'klavye = racecar_bringup.klavye:main',
        'waypoints = racecar_bringup.waypoints:main',
        'preflight = racecar_bringup.preflight:main',
    ]},
)
