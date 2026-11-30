"""dynamic_obstacle_monitor: hold the robot before it drives into a moving obstacle's path.

Inputs:  /scan (LaserScan), /map (OccupancyGrid, latched), TF map -> laser and map -> base.
Outputs: /safety/dynamic_hold (std_msgs/Bool, every scan): True = do not drive forward now.
         /safety/dynamic_backoff (std_msgs/Bool, every scan): True = reverse slowly now (the
         obstacle would reach the robot even standing still; see dynamic_obstacles.py step 5).
         /mission/events (std_msgs/String, JSON 'dynamic_hold' / 'dynamic_release' with the
         reason; recorded by metrics_logger) and a log line when the hold changes.

safety_gate turns a fresh True into the state WAIT_DYNAMIC (forward motion blocked, turning
allowed). The maths is in dynamic_obstacles.py (see its docstring and the tests).
Parameters: config/safety.yaml, section dynamic_obstacle_monitor (declared by type only, so
every value must come from the YAML).
"""
import json
import math
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from amr_safety.dynamic_obstacles import (DynParams, Grid, HoldFilter, Tracker, clusters,
                                          hold_decision, unexplained_points)

FLOAT_PARAMS = ['free_radius', 'max_range', 'cluster_gap', 'assoc_distance', 'track_timeout',
                'velocity_alpha', 'moving_speed', 'max_speed', 'min_travel', 'obstacle_radius',
                'margin', 'stand_radius', 'backoff_speed', 'lane_half_width', 'sim_speed', 'horizon', 'sim_dt', 'release_delay', 'fp_x_min',
                'fp_x_max', 'fp_half_width']
INT_PARAMS = ['min_cluster_points', 'min_track_updates']


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DynamicObstacleMonitor(Node):
    def __init__(self):
        super().__init__('dynamic_obstacle_monitor')
        for n in FLOAT_PARAMS:
            self.declare_parameter(n, Parameter.Type.DOUBLE)
        for n in INT_PARAMS:
            self.declare_parameter(n, Parameter.Type.INTEGER)
        for n in ('map_frame', 'base_frame'):
            self.declare_parameter(n, Parameter.Type.STRING)
        self.declare_parameter('debug_every', Parameter.Type.INTEGER)   # 0 = no debug lines
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = DynParams(**{n: gp(n) for n in FLOAT_PARAMS + INT_PARAMS})
        self.map_frame, self.base_frame = gp('map_frame'), gp('base_frame')
        self.debug_every = gp('debug_every')
        self.n_scans = 0
        self.n_tf_fail = 0
        self.proc_time = 0.0             # wall seconds per scan, smoothed (debug line)
        # Scans wait here until TF for their own stamp exists: the EKF's odom->base for a
        # scan's time arrives a few ms AFTER the scan (task_a_run10: almost every immediate
        # lookup failed). Scans older than 0.5 s are dropped.
        self.pending = deque()
        self.last_tf_error = ''

        self.tf = Buffer()
        # Own spin thread: the TF subscription must keep receiving while on_scan runs
        # (with the node's single-threaded executor, every lookup timed out: task_a_run8).
        self.tf_listener = TransformListener(self.tf, self, spin_thread=True)
        self.grid = None
        self.tracker = Tracker(self.p)
        self.hold_filter = HoldFilter(self.p.release_delay)
        # Same delay for the back-off: without it the robot reversed a few cm, the standing-
        # still clearance crossed zero, and back-off toggled every 0.1-0.2 s (task_a_run18).
        self.backoff_filter = HoldFilter(self.p.release_delay)
        self.hold = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.hold_pub = self.create_publisher(Bool, '/safety/dynamic_hold', 10)
        self.backoff_pub = self.create_publisher(Bool, '/safety/dynamic_backoff', 10)
        self.back_off = False
        self.status_pub = self.create_publisher(String, '/mission/events', 10)
        self.get_logger().info(
            f'dynamic_obstacle_monitor up: horizon {self.p.horizon} s, sim speed '
            f'{self.p.sim_speed} m/s, moving >= {self.p.moving_speed} m/s')

    def on_map(self, msg):
        i = msg.info
        self.grid = Grid(list(msg.data), i.width, i.height, i.resolution,
                         i.origin.position.x, i.origin.position.y, self.p.free_radius)
        self.get_logger().info(f'map {i.width} x {i.height}: clear mask built')

    def pose(self, frame, stamp):
        """(x, y, yaw) of `frame` in the map at the scan time (raises TransformException).

        No waiting and no fallback to the latest pose: a pose from another time puts the walls
        in the wrong place, and they then look like obstacles (task_a_run9).
        """
        tr = self.tf.lookup_transform(self.map_frame, frame, stamp)
        t = tr.transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def on_scan(self, msg):
        """Queue the scan, then process every queued scan whose TF is available (oldest first)."""
        if self.grid is None:
            return
        self.pending.append(msg)
        newest = Time.from_msg(msg.header.stamp)
        while self.pending:
            m = self.pending[0]
            st = Time.from_msg(m.header.stamp)
            try:
                poses = (self.pose(m.header.frame_id, st), self.pose(self.base_frame, st))
            except TransformException as e:
                if (newest - st).nanoseconds * 1e-9 > 0.5:     # TF never came: give up on it
                    self.pending.popleft()
                    self.n_tf_fail += 1
                    self.last_tf_error = str(e).split('.')[0][:80]
                    continue
                break                                          # try again on the next scan
            self.pending.popleft()
            self.process(m, st, *poses)

    def process(self, msg, stamp, laser_pose, robot_pose):
        t_start = time.monotonic()
        lx, ly, lyaw = laser_pose
        rx, ry, ryaw = robot_pose
        pts = []
        rmax = min(msg.range_max, self.p.max_range)
        for k, r in enumerate(msg.ranges):
            if not (msg.range_min < r < rmax):
                pts.append(None)
                continue
            a = lyaw + msg.angle_min + k * msg.angle_increment
            pts.append((lx + r * math.cos(a), ly + r * math.sin(a)))
        unexpl = unexplained_points(pts, self.grid)
        cents = clusters(unexpl, self.p)
        self.tracker.update(cents, stamp.nanoseconds * 1e-9)
        moving = self.tracker.moving()
        self.n_scans += 1
        self.proc_time = 0.9 * self.proc_time + 0.1 * (time.monotonic() - t_start)
        if self.debug_every and self.n_scans % self.debug_every == 0:
            self.get_logger().info(
                f'debug: t {stamp.nanoseconds * 1e-9:.1f} robot ({rx:.2f}, {ry:.2f}) '
                f'proc {self.proc_time * 1000:.1f} ms tf_fail {self.n_tf_fail} '
                f'({self.last_tf_error}) queued {len(self.pending)} points '
                f'{sum(q is not None for q in pts)} unexplained '
                f'{sum(q is not None for q in unexpl)} clusters {len(cents)} tracks '
                + str([(round(t.x, 2), round(t.y, 2), round(t.vx, 2), round(t.vy, 2), t.updates)
                       for t in self.tracker.tracks]))
        raw, raw_back_off, reason = hold_decision(rx, ry, ryaw, moving, self.p)
        hold = self.hold_filter.update(raw, stamp.nanoseconds * 1e-9)
        back_off = self.backoff_filter.update(raw_back_off, stamp.nanoseconds * 1e-9)
        self.hold_pub.publish(Bool(data=hold))
        self.backoff_pub.publish(Bool(data=back_off))
        if back_off != self.back_off:
            self.back_off = back_off
            self.get_logger().info(f'[t={stamp.nanoseconds * 1e-9:.2f}s] back off '
                                   f'{"ON" if back_off else "OFF"}: {reason}')
        if hold != self.hold:
            self.hold = hold
            t = stamp.nanoseconds * 1e-9
            self.get_logger().info(f'[t={t:.2f}s] dynamic hold {"ON" if hold else "OFF"}: {reason}')
            self.status_pub.publish(String(data=json.dumps({
                'event': 'dynamic_hold' if hold else 'dynamic_release', 't': round(t, 3),
                'reason': reason, 'robot': [round(rx, 2), round(ry, 2)],
                'moving_tracks': [[round(m.x, 2), round(m.y, 2), round(m.vx, 2),
                                   round(m.vy, 2)] for m in moving]})))


def main():
    rclpy.init()
    node = DynamicObstacleMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C / launch SIGINT
        pass
    except Exception:   # Humble: SIGINT can invalidate the context mid-spin (RCLError)
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
