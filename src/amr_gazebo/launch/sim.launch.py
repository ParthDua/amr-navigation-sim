"""Start Gazebo Fortress with a world, spawn the AMR, and bridge its topics to ROS.

ros2 launch amr_gazebo sim.launch.py world:=corridor.sdf x:=-3.0 headless:=false
Every task launch file in amr_bringup includes this one.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gz_pkg = FindPackageShare('amr_gazebo')
    desc_pkg = FindPackageShare('amr_description')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    world_path = PathJoinSubstitution([gz_pkg, 'worlds', world])
    # -r: start running immediately; -s: server only (no GUI window)
    gz_args = PythonExpression(["'-r ' + ('-s ' if '", headless, "' == 'true' else '') + '",
                                world_path, "'"])

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([desc_pkg, 'urdf', 'amr.urdf.xacro'])]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='corridor.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('x', default_value='-3.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': gz_args}.items()),

        # Publishes the fixed TFs (sensors) and the wheel TFs (from /joint_states).
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # Spawn the robot from the /robot_description topic.
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'amr',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-z', '0.02', '-Y', LaunchConfiguration('yaw')]),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': PathJoinSubstitution([gz_pkg, 'config', 'bridge.yaml']),
                          'use_sim_time': True}]),
    ])
