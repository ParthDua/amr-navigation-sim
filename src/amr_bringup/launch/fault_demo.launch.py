"""Fault demos for the independent safety layer (Task 1 section 4). No Nav2: the robot is driven
by fault_driver, a "blind" constant forward command, so only the safety gate can stop it.

  fault:=ultrasonic  rooms.sdf, robot in room B facing the 0.12 m low box (below the LiDAR
                     plane). Expect SLOW from 0.50 m, STOP_FRONT at 0.25 m (ultrasonic e-stop).
  fault:=lidar       coverage.sdf corridor, driving slowly forward; scan_relay drops /scan from
                     t=12 s for 5 s. Expect STOP_LIDAR_DROPOUT within scan_timeout (0.5 s),
                     then automatic recovery to OK when scans return.

ros2 launch amr_bringup fault_demo.launch.py fault:=ultrasonic headless:=true
ros2 launch amr_bringup fault_demo.launch.py fault:=lidar rviz:=true      (for the video)
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def setup(context):
    fault = context.launch_configurations['fault']
    bringup = get_package_share_directory('amr_bringup')
    with open(os.path.join(bringup, 'config', 'faults.yaml')) as f:
        sc = yaml.safe_load(f)[fault]          # scenario numbers live in config/faults.yaml
    sp = sc['spawn']
    safety_yaml = os.path.join(get_package_share_directory('amr_safety'), 'config', 'safety.yaml')
    run_name = context.launch_configurations['run_name'] or f'fault_{fault}'
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'base.launch.py')),
            launch_arguments={'world': sc['world'], 'x': str(sp['x']), 'y': str(sp['y']),
                              'yaw': str(sp['yaw']), 'safety': 'false',
                              'headless': context.launch_configurations['headless']}.items()),
        # Safety layer started here (not via base) so the dropout schedule can be set.
        Node(package='amr_safety', executable='safety_gate', name='safety_gate', output='screen',
             parameters=[safety_yaml, {'use_sim_time': True}]),
        Node(package='amr_safety', executable='scan_relay', name='scan_relay', output='screen',
             parameters=[safety_yaml, {'use_sim_time': True,
                                       'dropout_start_sec': float(sc['dropout_start']),
                                       'dropout_duration_sec': float(sc['dropout_duration'])}]),
        Node(package='amr_safety', executable='fault_driver', output='screen',
             parameters=[{'use_sim_time': True, 'speed': float(sc['speed']),
                          'start_delay': float(sc['start_delay']),
                          'duration': float(sc['duration'])}]),
    ]
    if context.launch_configurations['rviz'].lower() == 'true':
        # No map frame here (no AMCL): show everything in odom.
        actions.append(Node(package='rviz2', executable='rviz2', output='log', arguments=[
            '-d', os.path.join(get_package_share_directory('amr_description'), 'rviz',
                               'amr.rviz'), '-f', 'odom'],
            parameters=[{'use_sim_time': True}]))
    metrics_launch = os.path.join(get_package_share_directory('amr_evaluation'), 'launch',
                                  'metrics.launch.py')
    if os.path.exists(metrics_launch):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(metrics_launch),
                                                launch_arguments={'run_name': run_name}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fault', default_value='ultrasonic',
                              description='ultrasonic | lidar'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('run_name', default_value=''),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=setup),
    ])
