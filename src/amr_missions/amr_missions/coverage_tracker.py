"""coverage_tracker (Task C): measures coverage % and overlap % on an occupancy-style grid.

- Grid: cell_size cells over the corridor rectangle that coverage_planner MEASURED and published
  on /coverage/plan (origin on the left wall, length, width, yaw).
- Footprint trace: at every ground-truth pose (/ground_truth/odom, Gazebo world frame; used for
  evaluation only) all cells under the cleaning footprint are marked with the current segment id
  (/coverage/segment). Cleaning footprint = robot body width x cleaning_length, centred on the
  chassis (a simplification of a brush/mop under the robot; see docs/design/05_coverage.md).
- Per cell we keep the SET of segment ids that covered it. Overlap = covered by >= 2 segments.
- Free cells exclude map cells that are occupied or unknown (the inside of an obstacle is
  unknown: the LiDAR never sees it).
- Reported on two regions (both honest, they answer different questions):
    floor     : all free cells of the corridor
    reachable : free cells outside the wall-clearance band (c from the wall) between the lane
                start and end, i.e. the area the plan is meant to clean
  and with two pass definitions:
    all motion : every segment cleans (lanes, lane changes, detours). Turning in place at a
                 lane end re-sweeps cells of that lane, so this overlap is high.
    lanes only : only the planned boustrophedon lanes (segment id < 1000) count. This overlap
                 is the one to compare with the planned lane overlap.
Results: /coverage/stats (String JSON, 1 Hz), and on mission_done a JSON + PGM image in
output_dir/run_name/.
"""
import json
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import Int32, String

from amr_missions.coverage_math import coverage_stats


class CoverageTracker(Node):
    def __init__(self):
        super().__init__('coverage_tracker')
        params = [('cell_size', 0.05), ('clean_width', 0.5), ('clean_length', 0.4),
                  ('clean_offset_x', 0.18), ('output_dir', 'results'), ('run_name', 'task_c'),
                  ('min_segment_lane_only', False)]
        for n, d in params:
            self.declare_parameter(n, d)
        self.p = {n: self.get_parameter(n).value for n, _ in params}
        self.plan = None
        self.cells = None          # dict (i, j) -> set(segment ids)
        self.free = None           # set of (i, j) free cells
        self.reachable = None
        self.map = None
        self.segment = -1
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/coverage/plan', self.on_plan, latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Int32, '/coverage/segment', self.on_segment, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_pose, 20)
        self.create_subscription(String, '/mission/events', self.on_event, 10)
        self.stats_pub = self.create_publisher(String, '/coverage/stats', 10)
        self.create_timer(1.0, self.publish_stats)

    # corridor frame: x along the corridor from the origin, y = distance from the LEFT wall
    def to_corridor(self, X, Y):
        ox, oy = self.plan['corridor_origin']
        yaw = self.plan['corridor_yaw']
        dx, dy = X - ox, Y - oy
        return dx * math.cos(yaw) + dy * math.sin(yaw), dx * math.sin(yaw) - dy * math.cos(yaw)

    def to_world(self, x, y):
        ox, oy = self.plan['corridor_origin']
        yaw = self.plan['corridor_yaw']
        return ox + x * math.cos(yaw) + y * math.sin(yaw), oy + x * math.sin(yaw) - y * math.cos(yaw)

    def on_plan(self, msg):
        self.plan = json.loads(msg.data)
        self.build_grid()

    def on_map(self, msg):
        self.map = msg
        self.build_grid()

    def map_occupied(self, X, Y):
        m = self.map
        if m is None:
            return False
        i = int((X - m.info.origin.position.x) / m.info.resolution)
        j = int((Y - m.info.origin.position.y) / m.info.resolution)
        if 0 <= i < m.info.width and 0 <= j < m.info.height:
            v = m.data[j * m.info.width + i]
            return v > 50 or v < 0     # occupied, or unknown (e.g. inside an obstacle)
        return False

    def build_grid(self):
        if self.plan is None or self.cells is not None:
            return
        c = self.p['cell_size']
        # Grid spans the measured corridor: from the start wall region to the end wall.
        # Along x: from -(robot rear clearance) behind the start to the end wall.
        x_min = -1.0
        x_max = self.plan['lane_length'] + 1.2   # end_margin back to the end wall (approx.)
        self.nx = int((x_max - x_min) / c)
        self.ny = int(self.plan['measured_width'] / c)
        self.x_min = x_min
        clr = self.plan['clearance']
        W = self.plan['measured_width']
        self.free, self.reachable = set(), set()
        for i in range(self.nx):
            for j in range(self.ny):
                x, y = x_min + (i + 0.5) * c, (j + 0.5) * c
                X, Y = self.to_world(x, y)
                if self.map_occupied(X, Y):
                    continue
                self.free.add((i, j))
                if clr <= y <= W - clr and 0.0 <= x <= self.plan['lane_length']:
                    self.reachable.add((i, j))
        self.cells = {}
        self.get_logger().info(f'grid {self.nx} x {self.ny}, free {len(self.free)}, '
                               f'reachable {len(self.reachable)} (map {"yes" if self.map else "no"})')

    def on_segment(self, msg):
        self.segment = msg.data

    def on_pose(self, msg):
        if self.cells is None or self.segment < 0:
            return
        if self.p['min_segment_lane_only'] and self.segment >= 1000:
            return
        X, Y = msg.pose.pose.position.x, msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c = self.p['cell_size']
        hw, hl = self.p['clean_width'] / 2, self.p['clean_length'] / 2
        cx = X + self.p['clean_offset_x'] * math.cos(yaw)
        cy = Y + self.p['clean_offset_x'] * math.sin(yaw)
        # Sample the cleaning rectangle at half-cell spacing and mark the cells hit.
        n_l, n_w = int(2 * hl / (c / 2)) + 1, int(2 * hw / (c / 2)) + 1
        for a in range(n_l):
            for b in range(n_w):
                u = -hl + a * (2 * hl) / max(n_l - 1, 1)
                v = -hw + b * (2 * hw) / max(n_w - 1, 1)
                PX = cx + u * math.cos(yaw) - v * math.sin(yaw)
                PY = cy + u * math.sin(yaw) + v * math.cos(yaw)
                x, y = self.to_corridor(PX, PY)
                i, j = int((x - self.x_min) / c), int(y / c)
                if (i, j) in self.free:
                    self.cells.setdefault((i, j), set()).add(self.segment)

    def stats(self):
        out = {}
        for name, region in [('floor', self.free), ('reachable', self.reachable)]:
            for suffix, keep in [('', lambda seg: True), ('_lanes_only', lambda seg: seg < 1000)]:
                counts = [len([g for g in self.cells.get(k, ()) if keep(g)]) for k in region]
                cov, ovl = coverage_stats(counts)
                out[name + suffix] = {'coverage_pct': round(cov, 2),
                                      'overlap_pct': round(ovl, 2), 'cells': len(region)}
        return out

    def publish_stats(self):
        if self.cells is None:
            return
        self.stats_pub.publish(String(data=json.dumps(self.stats())))

    def on_event(self, msg):
        ev = json.loads(msg.data)
        if ev.get('event') != 'mission_done' or self.cells is None:
            return
        st = self.stats()
        st['plan'] = self.plan
        d = os.path.join(self.p['output_dir'], self.p['run_name'])
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, 'coverage.json'), 'w') as f:
            json.dump(st, f, indent=1)
        self.write_pgm(os.path.join(d, 'coverage.pgm'))
        self.get_logger().info(f'COVERAGE {json.dumps({k: v for k, v in st.items() if k != "plan"})}'
                               f' -> {d}')

    def write_pgm(self, path):
        """Grey image: black = obstacle/outside, dark grey = never covered, light = once,
        white = covered by 2+ segments (overlap)."""
        rows = []
        for j in range(self.ny):
            row = []
            for i in range(self.nx):
                if (i, j) not in self.free:
                    row.append(0)
                else:
                    n = len(self.cells.get((i, j), ()))
                    row.append(60 if n == 0 else (170 if n == 1 else 255))
            rows.append(row)
        with open(path, 'wb') as f:
            f.write(f'P5\n{self.nx} {self.ny}\n255\n'.encode())
            for row in rows:
                f.write(bytes(row))


def main():
    rclpy.init()
    node = CoverageTracker()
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
