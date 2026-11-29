"""Task C: autonomous corridor coverage (custom boustrophedon planner) in coverage.sdf.

ros2 launch amr_bringup task_c_coverage.launch.py
ros2 launch amr_bringup task_c_coverage.launch.py headless:=true rviz:=false overlap:=0.25
Results (coverage %, overlap %, grid image): results/<run_name>/coverage.json, coverage.pgm
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    task_yaml = os.path.join(get_package_share_directory('amr_missions'), 'config', 'task_c.yaml')
    map_yaml = os.path.join(get_package_share_directory('amr_navigation'), 'maps', 'coverage.yaml')
    metrics_launch = os.path.join(get_package_share_directory('amr_evaluation'), 'launch',
                                  'metrics.launch.py')
    arg = LaunchConfiguration
    sim_time = {'use_sim_time': True}
    actions = [
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('run_name', default_value='task_c'),
        DeclareLaunchArgument('overlap', default_value='0.10'),
        DeclareLaunchArgument('clearance', default_value='0.15'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'nav.launch.py')),
            launch_arguments={'world': 'coverage.sdf', 'x': '1.0', 'y': '0.0', 'yaw': '0.0',
                              'map': map_yaml, 'headless': arg('headless'),
                              'rviz': arg('rviz')}.items()),
        Node(package='amr_missions', executable='coverage_planner', output='screen',
             parameters=[task_yaml, sim_time,
                         {'overlap': ParameterValue(arg('overlap'), value_type=float),
                          'clearance': ParameterValue(arg('clearance'), value_type=float)}]),
        Node(package='amr_missions', executable='coverage_tracker', output='screen',
             parameters=[task_yaml, sim_time, {'run_name': arg('run_name')}]),
    ]
    if os.path.exists(metrics_launch):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(metrics_launch),
            launch_arguments={'run_name': arg('run_name')}.items()))
    return LaunchDescription(actions)
