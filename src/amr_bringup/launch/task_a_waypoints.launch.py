"""Task A: multi-waypoint navigation (A, B, C, Home) in rooms.sdf with a moving obstacle.

ros2 launch amr_bringup task_a_waypoints.launch.py            (GUI)
ros2 launch amr_bringup task_a_waypoints.launch.py headless:=true rviz:=false demo:=true

Stack: base (sim, drivers, EKF, safety) + AMCL on maps/rooms.yaml + Nav2 + moving_box +
waypoint_manager (+ task_a_demo for the runtime add/reorder calls) + metrics_logger.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    missions = get_package_share_directory('amr_missions')
    task_yaml = os.path.join(missions, 'config', 'task_a.yaml')
    wps_yaml = os.path.join(missions, 'config', 'waypoints_rooms.yaml')
    map_yaml = os.path.join(get_package_share_directory('amr_navigation'), 'maps', 'rooms.yaml')
    box_sdf = os.path.join(get_package_share_directory('amr_gazebo'), 'models', 'moving_box.sdf')
    arg = LaunchConfiguration
    sim_time = {'use_sim_time': True}

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'nav.launch.py')),
        launch_arguments={'world': 'rooms.sdf', 'x': '1.0', 'y': '1.0', 'yaw': '0.0',
                          'map': map_yaml, 'headless': arg('headless'),
                          'rviz': arg('rviz')}.items())

    metrics_launch = os.path.join(get_package_share_directory('amr_evaluation'), 'launch',
                                  'metrics.launch.py')
    actions = [
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('demo', default_value='true',
                              description='run task_a_demo (runtime add + reorder)'),
        DeclareLaunchArgument('run_name', default_value='task_a'),
        nav,
        # moving_box is spawned here, NOT part of rooms.sdf, so it is not in the SLAM map.
        TimerAction(period=5.0, actions=[
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-file', box_sdf, '-name', 'moving_box',
                            # start of its track; speed and half_period in task_a.yaml
                            '-x', '9.6', '-y', '3.0', '-z', '0.25']),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='box_bridge',
                 # ']' = ROS -> Gazebo only. One name on both sides, so remap the ROS side.
                 arguments=['/model/moving_box/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'],
                 remappings=[('/model/moving_box/cmd_vel', '/moving_box/cmd_vel')],
                 parameters=[sim_time]),
        ]),
        Node(package='amr_missions', executable='moving_obstacle', output='screen',
             parameters=[task_yaml, sim_time]),
        # Robot side: wait before crossing the moving box's path (WAIT_DYNAMIC in the gate).
        Node(package='amr_safety', executable='dynamic_obstacle_monitor', output='screen',
             parameters=[os.path.join(get_package_share_directory('amr_safety'), 'config',
                                      'safety.yaml'), sim_time]),
        Node(package='amr_missions', executable='waypoint_manager', output='screen',
             parameters=[task_yaml, sim_time, {'waypoints_file': wps_yaml}]),
        Node(package='amr_missions', executable='task_a_demo', output='screen',
             parameters=[task_yaml, sim_time], condition=IfCondition(arg('demo'))),
    ]
    if os.path.exists(metrics_launch):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(metrics_launch),
            launch_arguments={'run_name': arg('run_name')}.items()))
    return LaunchDescription(actions)
