"""Show the robot model in RViz without Gazebo (checks the Xacro and the TF tree).

ros2 launch amr_description display.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('amr_description')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'amr.urdf.xacro'])
    rviz_file = PathJoinSubstitution([pkg, 'rviz', 'amr.rviz'])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # No Gazebo here, so something must publish the wheel joint angles (all zero).
        Node(package='joint_state_publisher', executable='joint_state_publisher'),
        # No odom frame without Gazebo, so view from base_footprint.
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file, '-f', 'base_footprint'],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
