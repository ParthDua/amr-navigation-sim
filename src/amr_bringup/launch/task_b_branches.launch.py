"""Task B: branching-corridor mission (py_trees behaviour tree) in branches.sdf.

ros2 launch amr_bringup task_b_branches.launch.py
ros2 launch amr_bringup task_b_branches.launch.py headless:=true rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    task_yaml = os.path.join(get_package_share_directory('amr_missions'), 'config', 'task_b.yaml')
    map_yaml = os.path.join(get_package_share_directory('amr_navigation'), 'maps', 'branches.yaml')
    metrics_launch = os.path.join(get_package_share_directory('amr_evaluation'), 'launch',
                                  'metrics.launch.py')
    arg = LaunchConfiguration
    actions = [
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('run_name', default_value='task_b'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'nav.launch.py')),
            launch_arguments={'world': 'branches.sdf', 'x': '1.0', 'y': '0.0', 'yaw': '0.0',
                              'map': map_yaml, 'headless': arg('headless'),
                              'rviz': arg('rviz')}.items()),
        Node(package='amr_missions', executable='branch_mission', output='screen',
             parameters=[task_yaml, {'use_sim_time': True}]),
    ]
    if os.path.exists(metrics_launch):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(metrics_launch),
            launch_arguments={'run_name': arg('run_name')}.items()))
    return LaunchDescription(actions)
