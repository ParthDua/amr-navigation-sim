from glob import glob
from setuptools import setup

package_name = 'amr_drivers'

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
    description='ultrasonic_to_range, noisy wheel odometry, ground-truth helper',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'wheel_odometry = amr_drivers.wheel_odometry:main',
        'ultrasonic_to_range = amr_drivers.ultrasonic_to_range:main',
        'imu_covariance = amr_drivers.imu_covariance:main',
    ]},
)
