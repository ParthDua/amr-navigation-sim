"""Start the safety layer: scan_relay (/scan_raw -> /scan) and safety_gate (/cmd_vel -> /cmd_vel_safe).

    ros2 launch amr_safety safety.launch.py
    ros2 launch amr_safety safety.launch.py use_sim_time:=false
    ros2 launch amr_safety safety.launch.py safety_params:=/path/to/other_safety.yaml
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
        get_package_share_directory('amr_safety'), 'config', 'safety.yaml')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    safety_params = LaunchConfiguration('safety_params')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use the Gazebo /clock'),
        DeclareLaunchArgument('safety_params', default_value=default_params,
                              description='YAML with safety_gate and scan_relay parameters'),
        Node(package='amr_safety', executable='scan_relay', name='scan_relay',
             output='screen', parameters=[safety_params, {'use_sim_time': use_sim_time}]),
        Node(package='amr_safety', executable='safety_gate', name='safety_gate',
             output='screen', parameters=[safety_params, {'use_sim_time': use_sim_time}]),
    ])
