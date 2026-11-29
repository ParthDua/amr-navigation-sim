"""explore: drives the robot through a fixed list of goals so slam_toolbox can build the map.

Used only by the mapping launch file. Goals are given in WORLD coordinates (the same numbers as
docs/design/02_worlds.md). While mapping, the SLAM map frame starts at the robot's spawn pose, so
each goal is shifted by -spawn before it is sent. (The saved map is later shifted back by
scripts/save_map.py, so that during navigation map frame = world frame.)
Prints EXPLORE_DONE succeeded/total at the end so a script can wait for it.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='explore')
    nav.declare_parameter('goals', [0.0])          # flat list: x0, y0, yaw0, x1, y1, yaw1, ...
    nav.declare_parameter('spawn', [0.0, 0.0])     # world x, y of the spawn pose
    nav.declare_parameter('goal_timeout', 120.0)   # s per goal
    goals = list(nav.get_parameter('goals').value)
    sx, sy = nav.get_parameter('spawn').value
    timeout = nav.get_parameter('goal_timeout').value

    # No waitUntilNav2Active(): in testing its lifecycle get_state call to bt_navigator timed out
    # and it hung. Instead: bt_navigator REJECTS goals until it is active, so retry the first
    # goal until it is accepted (goToPose returns False on rejection).
    ok = 0
    n = len(goals) // 3
    for i in range(n):
        x, y, yaw = goals[3 * i:3 * i + 3]
        nav.info(f'explore goal {i + 1}/{n}: world ({x:.2f}, {y:.2f})')
        for attempt in range(60):
            if nav.goToPose(make_pose(nav, x - sx, y - sy, yaw)):
                break
            nav.info('goal rejected (Nav2 not active yet?), retrying in 2 s')
            time.sleep(2.0)
        start = nav.get_clock().now()
        while not nav.isTaskComplete():
            if (nav.get_clock().now() - start).nanoseconds * 1e-9 > timeout:
                nav.cancelTask()
                break
        result = nav.getResult()
        ok += result == TaskResult.SUCCEEDED
        nav.info(f'explore goal {i + 1}/{n}: {result}')
    print(f'EXPLORE_DONE {ok}/{n}', flush=True)
    nav.destroyNode()
    rclpy.try_shutdown()
