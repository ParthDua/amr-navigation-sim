from glob import glob
from setuptools import setup

package_name = 'amr_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Parth Dua',
    description='safety_gate: ultrasonic e-stop and LiDAR-dropout stop on cmd_vel',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'safety_gate = amr_safety.safety_gate:main',
        'scan_relay = amr_safety.scan_relay:main',
        'fault_driver = amr_safety.fault_driver:main',
        'dynamic_obstacle_monitor = amr_safety.dynamic_obstacle_monitor:main',
    ]},
)
