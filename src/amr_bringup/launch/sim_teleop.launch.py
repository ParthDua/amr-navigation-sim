"""Thursday milestone: robot in the corridor world, RViz, drive it by keyboard.

Terminal 1:  ros2 launch amr_bringup sim_teleop.launch.py
Terminal 2:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
(teleop needs its own terminal because it reads the keyboard.)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='corridor.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('amr_gazebo'), 'launch', 'sim.launch.py'])),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'headless': LaunchConfiguration('headless')}.items()),

        Node(package='rviz2', executable='rviz2',
             # No EKF / odom TF in this launch: view from the robot.
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('amr_description'), 'rviz', 'amr.rviz']),
                 '-f', 'base_footprint'],
             parameters=[{'use_sim_time': True}]),
    ])
