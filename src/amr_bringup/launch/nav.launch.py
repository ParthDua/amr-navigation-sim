"""Base stack + localisation (SLAM or AMCL on a saved map) + Nav2 navigation.

  slam:=true   slam_toolbox builds the map live (used by mapping.launch.py)
  slam:=false  map_server + AMCL on map:=<yaml>, initial pose = spawn pose (x, y, yaw)

Saved maps are shifted so that the map frame equals the Gazebo world frame (see
scripts/save_map.py), so AMCL's initial pose is simply the spawn pose in world coordinates.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_pkg = FindPackageShare('amr_navigation')
    nav2_yaml = PathJoinSubstitution([nav_pkg, 'params', 'nav2.yaml'])
    slam_yaml = PathJoinSubstitution([nav_pkg, 'params', 'slam.yaml'])
    arg = LaunchConfiguration
    as_float = lambda name: ParameterValue(arg(name), value_type=float)  # noqa: E731

    localization = GroupAction(condition=UnlessCondition(arg('slam')), actions=[
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[nav2_yaml, {'use_sim_time': True, 'yaml_filename': arg('map')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[nav2_yaml, {'use_sim_time': True,
                                     'initial_pose.x': as_float('x'),
                                     'initial_pose.y': as_float('y'),
                                     'initial_pose.yaw': as_float('yaw')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'amcl']}]),
    ])

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
        launch_arguments={'use_sim_time': 'true', 'slam_params_file': slam_yaml}.items(),
        condition=IfCondition(arg('slam')))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='rooms.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='1.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('safety', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('nav2_params', default_value=nav2_yaml,
                              description='Nav2 params (mapping.launch.py passes a merged copy)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('amr_bringup'), 'launch', 'base.launch.py'])),
            launch_arguments={k: arg(k) for k in
                              ['world', 'headless', 'x', 'y', 'yaw', 'safety']}.items()),
        localization,
        slam,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
            launch_arguments={'use_sim_time': 'true', 'params_file': arg('nav2_params'),
                              'autostart': 'true'}.items()),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(arg('rviz')),
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('amr_description'), 'rviz', 'amr.rviz']), '-f', 'map'],
             parameters=[{'use_sim_time': True}]),
    ])
