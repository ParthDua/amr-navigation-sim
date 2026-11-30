from glob import glob
from setuptools import setup

package_name = 'amr_evaluation'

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
    description='Metrics logger and analysis scripts',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'metrics_logger = amr_evaluation.metrics_logger:main',
        'square_drive = amr_evaluation.square_drive:main',
        'analyze_odometry = amr_evaluation.analyze_odometry:main',
        'analyze_mission = amr_evaluation.analyze_mission:main',
        'aggregate_runs = amr_evaluation.aggregate_runs:main',
        'status_overlay = amr_evaluation.status_overlay:main',
    ]},
)
