from glob import glob
from setuptools import setup

package_name = 'amr_missions'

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
    description='waypoint_manager, branch_mission (py_trees), coverage planner and tracker',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'explore = amr_missions.explore:main',
        'waypoint_manager = amr_missions.waypoint_manager:main',
        'moving_obstacle = amr_missions.moving_obstacle:main',
        'task_a_demo = amr_missions.task_a_demo:main',
        'branch_mission = amr_missions.branch_mission:main',
        'coverage_planner = amr_missions.coverage_planner:main',
        'coverage_tracker = amr_missions.coverage_tracker:main',
    ]},
)
