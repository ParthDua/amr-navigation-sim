"""Base stack shared by every task: simulation + drivers + EKF (+ safety layer).

  Gazebo --bridge--> /joint_states --> wheel_odometry --> /odom/wheel --+
                     /imu/data_raw --> imu_covariance --> /imu/data ------+--> EKF --> /odometry/filtered
                                                                                    + TF odom->base_footprint
                     /ultrasonic/*/scan/points --> ultrasonic_to_range --> /ultrasonic/*/range
                     /scan_raw --> scan_relay --> /scan
  /cmd_vel (Nav2 / teleop) --> safety_gate --> /cmd_vel_safe --bridge--> Gazebo

Included by task_a/b/c, mapping and fault_demo launch files.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    drivers_yaml = PathJoinSubstitution([FindPackageShare('amr_drivers'), 'config', 'drivers.yaml'])
    ekf_yaml = PathJoinSubstitution([FindPackageShare('amr_navigation'), 'params', 'ekf.yaml'])
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='corridor.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('x', default_value='-3.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('safety', default_value='true',
                              description='Start safety_gate + scan_relay'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('amr_gazebo'), 'launch', 'sim.launch.py'])),
            launch_arguments={k: LaunchConfiguration(k)
                              for k in ['world', 'headless', 'x', 'y', 'yaw']}.items()),

        Node(package='amr_drivers', executable='wheel_odometry', output='screen',
             parameters=[drivers_yaml, sim_time]),
        Node(package='amr_drivers', executable='ultrasonic_to_range', output='screen',
             parameters=[drivers_yaml, sim_time]),
        Node(package='amr_drivers', executable='imu_covariance', output='screen',
             parameters=[drivers_yaml, sim_time]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[ekf_yaml, sim_time]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('amr_safety'), 'launch', 'safety.launch.py'])),
            launch_arguments={'use_sim_time': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('safety'))),
    ])
