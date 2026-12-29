from glob import glob
from setuptools import setup

package_name = 'solo_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Thuhang',
    maintainer_email='todo@todo.com',
    description='Serial text bridge between ROS 2 and 3DR Solo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = solo_bridge.bridge_node:main',
            'teleop_key = solo_bridge.teleop_key:main',
            'sensor_monitor = solo_bridge.sensor_monitor:main',
            'c270_camera = solo_bridge.c270_camera:main',
            'mpc_setpoint = solo_bridge.mpc_setpoint:main',   # needs solo_mpc_hardware (Pi container)
            'target_observer = solo_bridge.target_observer:main',  # needs solo_mpc_hardware (Pi container)
            'free_scan = solo_bridge.free_scan:main',   # empty LaserScan when the LD19 is out (no avoidance)
            'virtual_scan = solo_bridge.virtual_scan:main',  # LaserScan of virtual poles (needs solo_mpc_hardware)
        ],
    },
)
