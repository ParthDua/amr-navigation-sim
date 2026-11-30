"""Start the metrics_logger and the RViz status_overlay. Task launch files include this one.

    ros2 launch amr_evaluation metrics.launch.py run_name:=task_a_run1
    ros2 launch amr_evaluation metrics.launch.py output_dir:=/abs/path/results

Output: <output_dir>/<run_name>/{trajectory.csv, events.csv, run_info.json}.
A relative output_dir is relative to the directory you launch from.
run_name '' (default) -> a timestamp such as 20261130_081500.

Including it from another launch file:
    IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_evaluation'), 'launch', 'metrics.launch.py')),
        launch_arguments={'run_name': 'task_a', 'use_sim_time': 'true'}.items())
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('amr_evaluation'), 'config', 'metrics.yaml')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    run_name = ParameterValue(LaunchConfiguration('run_name'), value_type=str)
    output_dir = ParameterValue(LaunchConfiguration('output_dir'), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('run_name', default_value='',
                              description="Run folder name ('' = timestamp)"),
        DeclareLaunchArgument('output_dir', default_value='results',
                              description='Parent folder for runs (relative = launch dir)'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use the Gazebo /clock'),
        DeclareLaunchArgument('metrics_params', default_value=default_params,
                              description='YAML with metrics_logger parameters'),
        Node(package='amr_evaluation', executable='metrics_logger', name='metrics_logger',
             output='screen',
             parameters=[LaunchConfiguration('metrics_params'),
                         {'use_sim_time': use_sim_time, 'run_name': run_name,
                          'output_dir': output_dir}]),
        # Text overlay for RViz (gate state + latest mission event); demos only.
        Node(package='amr_evaluation', executable='status_overlay', name='status_overlay',
             output='screen',
             parameters=[LaunchConfiguration('metrics_params'), {'use_sim_time': use_sim_time}]),
    ])
