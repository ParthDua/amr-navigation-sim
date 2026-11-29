"""Build a map of one world with slam_toolbox while Nav2 drives an explore route.

ros2 launch amr_bringup mapping.launch.py world:=rooms
Then save it with:  python3 scripts/save_map.py rooms   (scripts/build_maps.sh does both)
World settings (spawn pose, explore goals) come from amr_bringup/config/worlds.yaml.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def load_world(name):
    path = os.path.join(get_package_share_directory('amr_bringup'), 'config', 'worlds.yaml')
    with open(path) as f:
        return yaml.safe_load(f)[name]


def merge(base, over):
    """Recursive dict merge: values in `over` replace those in `base`."""
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            merge(base[k], v)
        else:
            base[k] = v
    return base


def mapping_params():
    """nav2.yaml + params/nav2_mapping_overrides.yaml, written to a temp file."""
    d = os.path.join(get_package_share_directory('amr_navigation'), 'params')
    with open(os.path.join(d, 'nav2.yaml')) as f:
        base = yaml.safe_load(f)
    with open(os.path.join(d, 'nav2_mapping_overrides.yaml')) as f:
        merge(base, yaml.safe_load(f))
    fd, path = tempfile.mkstemp(prefix='nav2_mapping_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(base, f)
    return path


def setup(context):
    name = context.launch_configurations['world']
    w = load_world(name)
    sx, sy, syaw = w['spawn']
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_bringup'), 'launch', 'nav.launch.py')),
        launch_arguments={'world': w['sdf'], 'x': str(sx), 'y': str(sy), 'yaw': str(syaw),
                          'slam': 'true', 'nav2_params': mapping_params(),
                          'headless': context.launch_configurations['headless'],
                          'rviz': context.launch_configurations['rviz']}.items())
    explore = Node(package='amr_missions', executable='explore', output='screen',
                   parameters=[{'use_sim_time': True,
                                'goals': [float(v) for g in w['explore_goals'] for v in g],
                                'spawn': [float(sx), float(sy)]}])
    return [nav, explore]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='rooms'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=setup),
    ])
