"""metrics_logger: records everything needed to score a run into CSV files.

Writes into <output_dir>/<run_name>/:
  trajectory.csv  one row every 1/rate seconds (sim time): ground truth (world and odom
                  frame), wheel odometry, EKF, AMCL, commands, LiDAR footprint clearance,
                  closest ultrasonic range, safety state.
  events.csv      t, source, json: every /mission/events message verbatim, plus each change
                  of the safety state (source 'safety') and the logger's own notes.
  run_info.json   the parameters and the spawn pose used for the odom-frame transform.

Ground truth is used ONLY here, for scoring. No navigation node reads it.

Subscribes:
  /ground_truth/odom   nav_msgs/Odometry   exact pose, world frame
  /odom/wheel          nav_msgs/Odometry   noisy wheel odometry, odom frame
  /odometry/filtered   nav_msgs/Odometry   EKF output, odom frame
  /amcl_pose           geometry_msgs/PoseWithCovarianceStamped   map (= world) frame
  /cmd_vel, /cmd_vel_safe   geometry_msgs/Twist
  /scan                sensor_msgs/LaserScan   -> min_clearance (geometry.min_footprint_clearance)
  ultrasonic_topics    sensor_msgs/Range       -> min_ultrasonic
  /safety/status       std_msgs/String (JSON with 'state')
  /mission/events      std_msgs/String (JSON)

A value older than `stale_timeout` is written as an empty cell, so a dead topic shows up
as gaps instead of a frozen last value (e.g. no clearance during a LiDAR dropout).
"""

import csv
import datetime
import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String

from amr_evaluation.geometry import (min_footprint_clearance, quat_to_yaw, world_to_odom)

TRAJ_COLUMNS = [
    't', 'gt_x', 'gt_y', 'gt_yaw', 'gt_odom_x', 'gt_odom_y', 'gt_odom_yaw',
    'wheel_x', 'wheel_y', 'wheel_yaw', 'ekf_x', 'ekf_y', 'ekf_yaw',
    'amcl_x', 'amcl_y', 'amcl_yaw', 'cmd_vx', 'cmd_wz', 'safe_vx', 'safe_wz',
    'min_clearance', 'min_ultrasonic', 'safety_state',
]
EVENT_COLUMNS = ['t', 'source', 'json']


def pose_xyyaw(pose):
    """geometry_msgs/Pose -> (x, y, yaw)."""
    q = pose.orientation
    return pose.position.x, pose.position.y, quat_to_yaw(q.x, q.y, q.z, q.w)


def cell(x, digits=4):
    """A number for the CSV: None -> '' (empty cell), inf stays 'inf'."""
    if x is None:
        return ''
    if isinstance(x, str):
        return x
    if math.isinf(x):
        return 'inf'
    return f'{x:.{digits}f}'


class MetricsLogger(Node):

    def __init__(self):
        super().__init__('metrics_logger')
        # Defaults here only so the node starts without a YAML; config/metrics.yaml sets them.
        self.declare_parameters('', [
            ('output_dir', 'results'),
            ('run_name', ''),                 # '' -> wall-clock timestamp
            ('rate', 10.0),                   # Hz, trajectory rows
            ('stale_timeout', 1.0),           # s; older values are written as empty cells
            ('spawn_from_first_gt', True),    # take the spawn pose from the first GT sample
            ('spawn_x', 0.0), ('spawn_y', 0.0), ('spawn_yaw', 0.0),   # used if the above is false
            ('near_miss_threshold', 0.10),    # m; saved in run_info.json for the analysis
            ('collision_threshold', 0.02),    # m
            ('footprint', [-0.12, 0.48, -0.25, 0.25]),   # x_min, x_max, y_min, y_max (m)
            ('lidar_offset', [0.25, 0.0]),               # lidar_link in base_footprint (m)
            ('ultrasonic_topics', [f'/ultrasonic/{n}/range' for n in (
                'us_front_left', 'us_front_right', 'us_rear_left', 'us_rear_right')]),
        ])
        gp = self.get_parameter
        self.rate = gp('rate').value
        self.stale_timeout = gp('stale_timeout').value
        self.footprint = tuple(gp('footprint').value)
        self.lidar_offset = tuple(gp('lidar_offset').value)
        if self.rate <= 0.0 or len(self.footprint) != 4 or len(self.lidar_offset) != 2:
            raise ValueError('rate must be > 0, footprint has 4 numbers, lidar_offset 2')
        us_topics = gp('ultrasonic_topics').value

        self.spawn = None   # (x0, y0, yaw0) once known
        if not gp('spawn_from_first_gt').value:
            self.spawn = (gp('spawn_x').value, gp('spawn_y').value, gp('spawn_yaw').value)

        # --- output files (line-buffered: every row reaches the OS as soon as it is written) ---
        run_name = gp('run_name').value or datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.run_dir = os.path.abspath(os.path.join(gp('output_dir').value, run_name))
        os.makedirs(self.run_dir, exist_ok=True)
        self.traj_file = open(os.path.join(self.run_dir, 'trajectory.csv'), 'w',
                              newline='', buffering=1)
        self.event_file = open(os.path.join(self.run_dir, 'events.csv'), 'w',
                               newline='', buffering=1)
        self.traj = csv.writer(self.traj_file)
        self.events = csv.writer(self.event_file)
        self.traj.writerow(TRAJ_COLUMNS)
        self.events.writerow(EVENT_COLUMNS)
        self.closed = False
        self.rows_since_sync = 0
        self.write_run_info()

        # --- latest values: name -> (value, receive time) ---
        self.latest = {}
        self.us_topics = list(us_topics)
        self.safety_state = None

        sensor = qos_profile_sensor_data   # best effort: also accepts reliable publishers
        reliable = QoSProfile(depth=50)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, sensor)
        self.create_subscription(Odometry, '/odom/wheel',
                                 lambda m: self.store('wheel', pose_xyyaw(m.pose.pose)), sensor)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 lambda m: self.store('ekf', pose_xyyaw(m.pose.pose)), sensor)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m: self.store('amcl', pose_xyyaw(m.pose.pose)), reliable)
        self.create_subscription(Twist, '/cmd_vel',
                                 lambda m: self.store('cmd', (m.linear.x, m.angular.z)), reliable)
        self.create_subscription(Twist, '/cmd_vel_safe',
                                 lambda m: self.store('safe', (m.linear.x, m.angular.z)), reliable)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor)
        for topic in self.us_topics:
            self.create_subscription(Range, topic,
                                     lambda m, t=topic: self.on_range(t, m), sensor)
        self.create_subscription(String, '/safety/status', self.on_safety, reliable)
        self.create_subscription(String, '/mission/events', self.on_mission_event, reliable)

        self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info(f'metrics_logger writing to {self.run_dir} at {self.rate} Hz')

    # ---------- helpers ----------

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def store(self, name, value):
        self.latest[name] = (value, self.now_sec())

    def fresh(self, name, now):
        """Latest value if it is younger than stale_timeout, else None."""
        item = self.latest.get(name)
        if item is None or now - item[1] > self.stale_timeout:
            return None
        return item[0]

    def write_event(self, source, text, t=None):
        if self.closed:
            return
        self.events.writerow([cell(self.now_sec() if t is None else t, 3), source, text])

    def write_run_info(self):
        params = {p: self.get_parameter(p).value for p in (
            'output_dir', 'run_name', 'rate', 'stale_timeout', 'spawn_from_first_gt',
            'near_miss_threshold', 'collision_threshold', 'footprint', 'lidar_offset')}
        params['run_name'] = os.path.basename(self.run_dir)   # the actual name, if '' was given
        params['footprint'] = list(params['footprint'])
        params['lidar_offset'] = list(params['lidar_offset'])
        info = {'params': params,
                'spawn': None if self.spawn is None else list(self.spawn),
                'columns': TRAJ_COLUMNS}
        with open(os.path.join(self.run_dir, 'run_info.json'), 'w') as f:
            json.dump(info, f, indent=2)

    # ---------- callbacks ----------

    def on_gt(self, msg):
        x, y, yaw = pose_xyyaw(msg.pose.pose)
        if self.spawn is None:   # spawn_from_first_gt: the first sample defines the odom frame
            self.spawn = (x, y, yaw)
            self.write_run_info()
            self.write_event('logger', json.dumps(
                {'event': 'spawn_from_first_gt', 'spawn': [round(v, 4) for v in self.spawn]}))
            self.get_logger().info(
                f'spawn pose from first ground truth: x={x:.3f} y={y:.3f} yaw={yaw:.3f}')
        self.store('gt', (x, y, yaw))

    def on_scan(self, msg):
        c = min_footprint_clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                    msg.range_min, msg.range_max,
                                    self.footprint, self.lidar_offset)
        self.store('clearance', c)

    def on_range(self, topic, msg):
        if math.isnan(msg.range):
            return
        self.store(topic, msg.range)

    def on_safety(self, msg):
        try:
            state = json.loads(msg.data).get('state')
        except (ValueError, AttributeError):
            state = None
        self.store('safety', state)
        if state != self.safety_state:   # log transitions only (status arrives at 20 Hz)
            self.safety_state = state
            self.write_event('safety', msg.data)

    def on_mission_event(self, msg):
        self.write_event('mission', msg.data)   # verbatim; the receive time is column t

    # ---------- the 10 Hz row ----------

    def on_timer(self):
        if self.closed:
            return
        now = self.now_sec()
        gt = self.fresh('gt', now)
        gt_odom = None
        if gt is not None and self.spawn is not None:
            gt_odom = world_to_odom(*gt, *self.spawn)

        def triple(v):
            return (None, None, None) if v is None else v

        cmd = self.fresh('cmd', now) or (None, None)
        safe = self.fresh('safe', now) or (None, None)
        us = [self.fresh(t, now) for t in self.us_topics]
        us = [v for v in us if v is not None]
        state = self.fresh('safety', now)

        values = [now, *triple(gt), *triple(gt_odom), *triple(self.fresh('wheel', now)),
                  *triple(self.fresh('ekf', now)), *triple(self.fresh('amcl', now)),
                  *cmd, *safe, self.fresh('clearance', now), min(us) if us else None]
        self.traj.writerow([cell(v, 3 if i == 0 else 4) for i, v in enumerate(values)]
                           + [state or ''])
        self.rows_since_sync += 1
        if self.rows_since_sync >= self.rate:   # about once a second: force to disk
            self.sync()

    def sync(self):
        for f in (self.traj_file, self.event_file):
            f.flush()
            os.fsync(f.fileno())
        self.rows_since_sync = 0

    def close(self):
        if self.closed:
            return
        self.write_event('logger', json.dumps({'event': 'logger_stop'}))
        self.sync()
        self.closed = True
        self.traj_file.close()
        self.event_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:   # Humble: SIGINT can invalidate the context mid-spin (RCLError)
        if rclpy.ok():
            raise
    finally:
        node.close()
        print(f'metrics_logger: data saved in {node.run_dir}', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
