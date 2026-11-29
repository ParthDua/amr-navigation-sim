"""coverage_planner (Task C): custom boustrophedon corridor coverage.

Steps:
 1. MEASURE  the corridor from the LiDAR while standing still at the start: left and right wall
             distances (perpendicular, median over several scans) -> width W; distance to the end
             wall -> usable lane length. Corridor axis = robot heading at the start.
 2. PLAN     coverage_math.compute_lanes(W, robot_width, overlap, clearance) -> n lanes and
             offsets; boustrophedon_waypoints -> lane start/end points; corridor_to_world.
 3. DRIVE    for each lane: a lane-change manoeuvre onto the lane start (coverage_path.py:
             spin to face the corridor middle, drive forward (towards the middle) or back up
             (towards a wall) onto the lane, spin to its heading, using Nav2's /spin,
             /drive_on_heading and /backup behaviours), then FollowPath along OUR straight lane line
             (Nav2's controller tracks it; the global planner is not used on the lane because it
             would pull the robot towards the low-cost corridor middle). NavigateToPose was tried
             first for the lane change and failed: to move sideways onto an outer lane it turned
             the robot to FACE the wall, and the 0.48 m front overhang cannot fit (task_c_run1).
 4. AVOID    while following, watch the LiDAR for an obstacle ON the lane ahead. If one is found:
             cancel the lane, NavigateToPose to the corridor MIDDLE a bit past the obstacle (Nav2
             plans around it; the middle is always reachable), do the same lane-change manoeuvre
             back onto the lane there, then resume FollowPath for the rest of the lane.
The current segment id is published on /coverage/segment (lane i -> i, transition to lane i ->
1000 + i, detour k -> 2000 + k) so coverage_tracker can count distinct passes (overlap).
"""
import json
import math
import statistics

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import BackUp, DriveOnHeading, FollowPath, NavigateToPose, Spin
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformListener

from amr_missions.coverage_math import boustrophedon_waypoints, compute_lanes, corridor_to_world
from amr_missions.coverage_path import transition_steps, wrap


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def sector_values(scan, centre, half_width):
    """(angle, range) of valid rays within +-half_width of centre."""
    out = []
    for i, r in enumerate(scan.ranges):
        a = scan.angle_min + i * scan.angle_increment
        d = math.atan2(math.sin(a - centre), math.cos(a - centre))
        if abs(d) <= half_width and scan.range_min <= r <= scan.range_max:
            out.append((a, r))
    return out


class CoveragePlanner(Node):
    def __init__(self):
        super().__init__('coverage_planner')
        params = [('robot_width', 0.5), ('overlap', 0.10), ('clearance', 0.10),
                  ('lidar_x', 0.25), ('robot_front', 0.48), ('end_margin', 1.2),
                  ('measure_scans', 20), ('side_sector', 0.17), ('front_sector', 0.05),
                  ('path_step', 0.05), ('detect_distance', 0.6), ('detect_half_width', 0.30),
                  ('obstacle_clear', 0.7), ('detour_step', 0.5), ('frame_id', 'map'),
                  ('base_frame', 'base_footprint'), ('backup_speed', 0.15),
                  ('outer_lane_shortfall', 0.03)]
        for n, d in params:
            self.declare_parameter(n, d)
        self.p = {n: self.get_parameter(n).value for n, _ in params}

        self.scan = None
        self.scans = []
        self.state = 'WAIT_NAV2'
        self.lanes = []            # list of (start_xy, end_xy, heading) in world
        self.lane = 0
        self.detours = 0
        self.resume_s = 0.0        # where to start following on the current lane (m from start)
        self.active_goal = None
        self.t0 = None
        self.cancelling = False    # a FollowPath cancel (for a detour) is in flight
        self.detour_s = 0.0

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.follow = ActionClient(self, FollowPath, 'follow_path')
        self.spin = ActionClient(self, Spin, 'spin')
        self.backup = ActionClient(self, BackUp, 'backup')
        self.drive = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.steps = []
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.events = self.create_publisher(String, '/mission/events', 10)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.plan_pub = self.create_publisher(String, '/coverage/plan', latched)
        self.seg_pub = self.create_publisher(Int32, '/coverage/segment', 10)
        self.path_pub = self.create_publisher(Path, '/coverage/lane_path', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.segment = -1
        self.create_timer(0.1, self.tick)
        self.lifecycle_future = None

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def emit(self, event, **kw):
        kw.update(event=event, t=round(self.now(), 3))
        self.events.publish(String(data=json.dumps(kw)))
        self.get_logger().info(f'EVENT {json.dumps(kw)}')

    def set_segment(self, seg):
        self.segment = seg
        self.seg_pub.publish(Int32(data=seg))

    def on_scan(self, msg):
        self.scan = msg
        if self.state == 'MEASURE':
            self.scans.append(msg)

    def robot_pose(self):
        try:
            t = self.tf.lookup_transform(self.p['frame_id'], self.p['base_frame'], Time())
        except Exception:  # noqa: BLE001 - TF not ready yet
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def pose_msg(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.p['frame_id']
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    # ---------- state machine ----------
    def tick(self):
        self.seg_pub.publish(Int32(data=self.segment))
        if self.state == 'WAIT_NAV2':
            self.wait_nav2()
        elif self.state == 'MEASURE':
            if len(self.scans) >= self.p['measure_scans'] and self.robot_pose() is not None:
                self.measure_and_plan()
        elif self.state == 'FOLLOW' and not self.cancelling:
            self.check_obstacle()

    def wait_nav2(self):
        if self.lifecycle_future is None:
            if self.lifecycle.service_is_ready():
                self.lifecycle_future = self.lifecycle.call_async(GetState.Request())
            return
        if not self.lifecycle_future.done():
            return
        label = self.lifecycle_future.result().current_state.label
        self.lifecycle_future = None
        if label == 'active' and all(c.server_is_ready() for c in
                                     (self.nav, self.follow, self.spin, self.backup,
                                      self.drive)):
            self.scans = []
            self.state = 'MEASURE'
            self.get_logger().info('Nav2 active: measuring the corridor')

    def measure_and_plan(self):
        p = self.p
        lefts, rights, fronts = [], [], []
        for s in self.scans:
            # Perpendicular wall distance from each ray: r * |sin(angle)|, so rays a few degrees
            # off 90 deg still measure the wall correctly. Median over rays and scans rejects noise.
            lv = [r * abs(math.sin(a)) for a, r in sector_values(s, math.pi / 2, p['side_sector'])]
            rv = [r * abs(math.sin(a)) for a, r in sector_values(s, -math.pi / 2, p['side_sector'])]
            fv = [r * math.cos(a) for a, r in sector_values(s, 0.0, p['front_sector'])]
            if lv and rv and fv:
                lefts.append(statistics.median(lv))
                rights.append(statistics.median(rv))
                fronts.append(statistics.median(fv))
        if not lefts:
            self.get_logger().error('no valid side/front rays: cannot measure the corridor')
            self.state = 'FAILED'
            return
        left, right, front = (statistics.median(lefts), statistics.median(rights),
                              statistics.median(fronts))
        width = left + right                       # LiDAR is on the robot centreline (y = 0)
        x0, y0, yaw = self.robot_pose()
        # Distance from the axle to the end wall, minus the margin needed to turn round there.
        length = front + p['lidar_x'] - p['end_margin']
        plan = compute_lanes(width, p['robot_width'], p['overlap'], p['clearance'])
        # Corridor frame origin on the LEFT wall level with the robot, x along the robot heading.
        ox = x0 - left * math.sin(yaw)
        oy = y0 + left * math.cos(yaw)
        corr_pts = boustrophedon_waypoints(plan.offsets, 0.0, length)
        world = corridor_to_world(corr_pts, ox, oy, yaw)
        self.corridor = (ox, oy, yaw, width)
        self.lanes = [((world[2 * i][0], world[2 * i][1]), (world[2 * i + 1][0],
                       world[2 * i + 1][1]), world[2 * i][2]) for i in range(plan.n_lanes)]
        info = {'measured_width': round(width, 3), 'left': round(left, 3),
                'right': round(right, 3), 'front': round(front, 3), 'lane_length': round(length, 3),
                'n_lanes': plan.n_lanes, 'shift': round(plan.shift, 4),
                'offsets_from_left': [round(o, 4) for o in plan.offsets],
                'actual_overlap': round(plan.actual_overlap, 4),
                'robot_width': p['robot_width'], 'overlap': p['overlap'],
                'clearance': p['clearance'],
                'corridor_origin': [round(ox, 3), round(oy, 3)], 'corridor_yaw': round(yaw, 4),
                'lanes_world': [[list(map(lambda v: round(v, 3), a)),
                                 list(map(lambda v: round(v, 3), b))] for a, b, _ in self.lanes]}
        self.plan_pub.publish(String(data=json.dumps(info)))
        self.t0 = self.now()
        self.emit('mission_start', mission='coverage')
        self.emit('coverage_plan', **info)
        self.lane = 0
        self.goto_lane_start()

    def middle_point(self):
        """A point on the corridor centre line (world frame)."""
        ox, oy, cyaw, width = self.corridor
        (x, y, _), = corridor_to_world([(0.0, width / 2.0, 0.0)], ox, oy, cyaw)
        return x, y

    def lane_point(self, i, s):
        (ax, ay), (bx, by), h = self.lanes[i]
        L = math.hypot(bx - ax, by - ay)
        return ax + (bx - ax) * s / L, ay + (by - ay) * s / L, h, L

    def goto_lane_start(self):
        if self.lane >= len(self.lanes):
            self.state = 'DONE'
            self.set_segment(-1)
            self.emit('mission_done', outcome='DONE', lanes=len(self.lanes),
                      detours=self.detours, mission_time=round(self.now() - self.t0, 2))
            return
        self.resume_s = 0.0
        x, y, h, _ = self.lane_point(self.lane, 0.0)
        self.set_segment(1000 + self.lane)
        self.state = 'GOTO_START'
        pose = self.robot_pose()
        outer = self.lane in (0, len(self.lanes) - 1)
        self.steps = transition_steps(pose[:2], (x, y), h, self.middle_point(),
                                      self.p['outer_lane_shortfall'] if outer else 0.0)
        self.emit('lane_change', lane=self.lane,
                  steps=[[k, round(v, 3)] for k, v in self.steps])
        self.next_step()

    def next_step(self):
        """Run the lane-change steps one after another; then follow the lane."""
        if not self.steps:
            self.start_follow()
            return
        kind, value = self.steps.pop(0)
        if kind == 'spin':
            pose = self.robot_pose()
            goal = Spin.Goal()
            yaw_now = pose[2] if pose is not None else value     # no TF: skip this turn
            goal.target_yaw = float(wrap(value - yaw_now))       # Spin takes a RELATIVE angle
            goal.time_allowance.sec = 15
            client = self.spin
        else:   # 'backup' or 'forward': same goal fields (distance, speed, time allowance)
            goal = BackUp.Goal() if kind == 'backup' else DriveOnHeading.Goal()
            goal.target.x = float(value)
            goal.speed = float(self.p['backup_speed'])
            goal.time_allowance.sec = int(value / self.p['backup_speed']) + 5
            client = self.backup if kind == 'backup' else self.drive

        def on_result(fut, kind=kind):
            if fut.result().status != 4:   # not SUCCEEDED: note it and carry on with the next step
                self.emit('lane_change_step_failed', lane=self.lane, step=kind,
                          status=fut.result().status)
            self.next_step()

        def on_accept(fut):
            h = fut.result()
            if not h.accepted:
                self.emit('lane_change_step_rejected', lane=self.lane, step=kind)
                self.next_step()
                return
            h.get_result_async().add_done_callback(on_result)

        client.send_goal_async(goal).add_done_callback(on_accept)

    def start_follow(self):
        i = self.lane
        _, _, h, L = self.lane_point(i, 0.0)
        path = Path()
        path.header.frame_id = self.p['frame_id']
        path.header.stamp = self.get_clock().now().to_msg()
        s = self.resume_s
        while s < L:
            x, y, _, _ = self.lane_point(i, s)
            path.poses.append(self.pose_msg(x, y, h))
            s += self.p['path_step']
        x, y, _, _ = self.lane_point(i, L)
        path.poses.append(self.pose_msg(x, y, h))
        self.path_pub.publish(path)
        self.set_segment(i)
        self.state = 'FOLLOW'
        self.cancelling = False
        self.emit('lane_follow', lane=i, from_s=round(self.resume_s, 2), length=round(L, 2))
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        self.follow.send_goal_async(goal).add_done_callback(self.on_follow_accepted)

    def on_follow_accepted(self, fut):
        h = fut.result()
        if not h.accepted:
            self.emit('lane_rejected', lane=self.lane)
            self.lane += 1
            self.goto_lane_start()
            return
        self.active_goal = h
        h.get_result_async().add_done_callback(self.on_follow_done)

    def on_follow_done(self, fut):
        status = fut.result().status
        self.active_goal = None
        if self.state == 'DETOUR_PENDING':
            self.start_detour()
            return
        ok = status == 4   # GoalStatus.STATUS_SUCCEEDED
        self.emit('lane_done', lane=self.lane, ok=ok, status=status)
        self.lane += 1
        self.goto_lane_start()

    def check_obstacle(self):
        """Is there an obstacle ON this lane, ahead of the robot, before the lane end?"""
        pose, scan = self.robot_pose(), self.scan
        if pose is None or scan is None:
            return
        x, y, yaw = pose
        (ax, ay), (bx, by), _ = self.lanes[self.lane]
        L = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / L, (by - ay) / L            # lane direction
        s_robot = (x - ax) * ux + (y - ay) * uy
        lx = x + self.p['lidar_x'] * math.cos(yaw)
        ly = y + self.p['lidar_x'] * math.sin(yaw)
        hits = []
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min <= r <= scan.range_max):
                continue
            a = yaw + scan.angle_min + i * scan.angle_increment
            px, py = lx + r * math.cos(a), ly + r * math.sin(a)
            s = (px - ax) * ux + (py - ay) * uy           # along the lane
            lat = -(px - ax) * uy + (py - ay) * ux        # across the lane
            ahead = s - s_robot - self.p['robot_front']
            if (abs(lat) < self.p['detect_half_width'] and 0.0 < ahead < self.p['detect_distance']
                    and s < L - 0.1):
                hits.append(s)
        if len(hits) >= 3:                                 # a few rays, not one noisy ray
            self.detour_s = min(hits) + self.p['obstacle_clear']
            self.emit('obstacle_on_lane', lane=self.lane, at_s=round(min(hits), 2),
                      robot_s=round(s_robot, 2))
            self.state = 'DETOUR_PENDING'
            self.cancelling = True
            if self.active_goal is not None:
                self.active_goal.cancel_goal_async()

    def start_detour(self):
        _, _, h, L = self.lane_point(self.lane, 0.0)
        if self.detour_s >= L:
            self.emit('detour_past_lane_end', lane=self.lane)
            self.lane += 1
            self.goto_lane_start()
            return
        # Target: the corridor middle at the lane's position detour_s (the lane itself may be next
        # to a wall, where the robot cannot arrive sideways). Lane i runs from s = 0 to L in the
        # direction of h; its start point is at corridor x = 0 or x = L.
        (ax, ay), _, _ = self.lanes[self.lane]
        ox, oy, cyaw, width = self.corridor
        x_lane = (ax - ox) * math.cos(cyaw) + (ay - oy) * math.sin(cyaw)   # corridor x of start
        forward = math.cos(wrap(h - cyaw)) > 0
        cx = x_lane + (self.detour_s if forward else -self.detour_s)
        (x, y, _), = corridor_to_world([(cx, width / 2.0, 0.0)], ox, oy, cyaw)
        self.detours += 1
        self.set_segment(2000 + self.detours)
        self.state = 'DETOUR'
        self.emit('detour', lane=self.lane, target_s=round(self.detour_s, 2),
                  target=[round(x, 2), round(y, 2)])
        self.send_nav(x, y, h, self.on_detour_done)

    def on_detour_done(self, ok):
        if ok:
            self.resume_s = self.detour_s
            lx, ly, h, _ = self.lane_point(self.lane, self.detour_s)
            outer = self.lane in (0, len(self.lanes) - 1)
            self.steps = transition_steps(self.robot_pose()[:2], (lx, ly), h, self.middle_point(),
                                          self.p['outer_lane_shortfall'] if outer else 0.0)
            self.emit('resume_lane', lane=self.lane, from_s=round(self.resume_s, 2),
                      steps=[[k, round(v, 3)] for k, v in self.steps])
            self.next_step()            # lane change back onto the lane, then start_follow()
        else:
            self.detour_s += self.p['detour_step']   # try a bit further along the lane
            self.start_detour()

    def send_nav(self, x, y, yaw, done_cb):
        goal = NavigateToPose.Goal()
        goal.pose = self.pose_msg(x, y, yaw)

        def on_result(fut):
            done_cb(fut.result().status == 4)

        def on_accept(fut):
            h = fut.result()
            if not h.accepted:
                done_cb(False)
                return
            h.get_result_async().add_done_callback(on_result)

        self.nav.send_goal_async(goal).add_done_callback(on_accept)


def main():
    rclpy.init()
    node = CoveragePlanner()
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
