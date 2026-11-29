"""waypoint_manager (Task A): sequential multi-waypoint navigation through Nav2.

- Waypoints (A, B, C, Home) come from a YAML file; services change them at runtime:
    /waypoints/add, /waypoints/remove, /waypoints/reorder, /waypoints/list,
    /mission/start, /mission/cancel (std_srvs/Trigger)
- Each waypoint is one Nav2 NavigateToPose goal (our own action client, no helper library).
- A failed waypoint (Nav2 aborts, or our goal_timeout expires) goes through the configurable
  blocked-waypoint policy (retry / skip / abort; see waypoint_logic.py).
- Every outcome is reported on /mission/events (JSON) and logged; the evaluation logger records it.

Dynamic obstacles are handled by Nav2 itself (LiDAR obstacle layer + ultrasonic range layer
in the costmaps, replanning in the behaviour tree); this node only sequences the goals.
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from amr_interfaces.msg import Waypoint as WaypointMsg
from amr_interfaces.srv import AddWaypoint, ListWaypoints, RemoveWaypoint, ReorderWaypoints
from amr_missions.waypoint_logic import POLICIES, Waypoint, WaypointQueue, decide_after_failure


class WaypointManager(Node):
    def __init__(self):
        super().__init__('waypoint_manager')
        for name, default in [('waypoints_file', ''), ('blocked_policy', 'retry'),
                              ('max_retries', 2), ('goal_timeout', 90.0), ('retry_wait', 2.0),
                              ('return_home', True), ('home_name', 'Home'),
                              ('autostart', True), ('frame_id', 'map')]:
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.policy = g('blocked_policy')
        if self.policy not in POLICIES:
            raise ValueError(f'blocked_policy must be one of {POLICIES}')
        self.max_retries, self.goal_timeout = g('max_retries'), g('goal_timeout')
        self.retry_wait, self.frame_id = g('retry_wait'), g('frame_id')

        with open(g('waypoints_file')) as f:
            data = yaml.safe_load(f)
        wps = [Waypoint(w['name'], float(w['x']), float(w['y']), float(w['yaw']))
               for w in data['waypoints']]
        self.queue = WaypointQueue(wps, g('home_name'), g('return_home'))

        self.state = 'IDLE'          # IDLE -> RUNNING -> DONE / ABORTED / CANCELLED
        self.active = None           # Waypoint being driven to
        self.attempts = 0
        self.goal_handle = None
        self.goal_sent_at = None
        self.retry_at = None
        self.results = []            # one dict per finished waypoint
        self.mission_t0 = None

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.events = self.create_publisher(String, '/mission/events', 10)
        self.create_service(AddWaypoint, '/waypoints/add', self.srv_add)
        self.create_service(RemoveWaypoint, '/waypoints/remove', self.srv_remove)
        self.create_service(ReorderWaypoints, '/waypoints/reorder', self.srv_reorder)
        self.create_service(ListWaypoints, '/waypoints/list', self.srv_list)
        self.create_service(Trigger, '/mission/start', self.srv_start)
        self.create_service(Trigger, '/mission/cancel', self.srv_cancel)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'loaded {self.queue.names()} policy={self.policy} '
                               f'max_retries={self.max_retries}')
        if g('autostart'):
            self.start_mission()

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def emit(self, event, **kw):
        kw.update(event=event, t=round(self.now(), 3))
        self.events.publish(String(data=json.dumps(kw)))
        self.get_logger().info(f'EVENT {json.dumps(kw)}')

    def start_mission(self):
        self.state = 'RUNNING'
        self.mission_t0 = None       # set when the first goal is actually sent

    def finish(self, state):
        self.state = state
        reached = [r['name'] for r in self.results if r['outcome'] == 'reached']
        skipped = [r['name'] for r in self.results if r['outcome'] == 'skipped']
        self.emit('mission_done', outcome=state, reached=reached, skipped=skipped,
                  mission_time=round(self.now() - (self.mission_t0 or self.now()), 2))

    # ---------- main loop ----------
    def tick(self):
        if self.state != 'RUNNING':
            return
        if self.active is None:
            if self.retry_at is not None:
                return
            self.active = self.queue.pop_next()
            self.attempts = 0
            if self.active is None:
                self.finish('DONE')
                return
            self.send_goal()
        elif self.retry_at is not None and self.now() >= self.retry_at:
            self.retry_at = None
            self.send_goal()
        elif (self.goal_handle is not None and self.goal_sent_at is not None
              and self.now() - self.goal_sent_at > self.goal_timeout):
            self.get_logger().warn(f'{self.active.name}: goal timeout ({self.goal_timeout} s)')
            self.goal_sent_at = None
            self.goal_handle.cancel_goal_async()   # result callback then sees CANCELED

    def send_goal(self):
        if not self.nav.server_is_ready():
            self.get_logger().info('waiting for navigate_to_pose action server...',
                                   throttle_duration_sec=5.0)
            self.retry_at = self.now() + 1.0       # try again shortly, not counted as attempt
            return
        wp = self.active
        self.attempts += 1
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = wp.x, wp.y
        goal.pose.pose.orientation.z = math.sin(wp.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(wp.yaw / 2.0)
        if self.mission_t0 is None:
            self.mission_t0 = self.now()
            self.emit('mission_start', waypoints=[wp.name] + self.queue.names(),
                      policy=self.policy)
        self.emit('goal_sent', name=wp.name, goal=[wp.x, wp.y, wp.yaw], attempt=self.attempts)
        self.goal_handle = None
        self.goal_sent_at = self.now()
        self.nav.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            # bt_navigator rejects goals until it is active: wait and resend (not an attempt).
            self.get_logger().info('goal rejected (Nav2 not active yet?), retrying')
            self.attempts -= 1
            self.retry_at = self.now() + 2.0
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        wp, self.goal_handle, self.goal_sent_at = self.active, None, None
        if self.state != 'RUNNING' or wp is None:
            return
        duration = round(self.now() - self.mission_t0, 2)
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.record(wp, 'reached', duration)
            self.active = None
            return
        why = {GoalStatus.STATUS_ABORTED: 'nav2_aborted',
               GoalStatus.STATUS_CANCELED: 'timeout_or_cancel'}.get(status, f'status_{status}')
        action = decide_after_failure(self.policy, self.attempts, self.max_retries)
        self.get_logger().warn(f'{wp.name}: attempt {self.attempts} failed ({why}) -> {action}')
        self.emit('waypoint_failed_attempt', name=wp.name, attempt=self.attempts, reason=why,
                  action=action)
        if action == 'retry':
            self.retry_at = self.now() + self.retry_wait
        elif action == 'skip':
            self.record(wp, 'skipped', duration, reason=why)
            self.active = None
        else:
            self.record(wp, 'aborted', duration, reason=why)
            self.active = None
            self.finish('ABORTED')

    def record(self, wp, outcome, t_mission, reason=''):
        r = {'name': wp.name, 'goal': [wp.x, wp.y, wp.yaw], 'outcome': outcome,
             'attempts': self.attempts, 'mission_time_at_result': t_mission}
        if reason:
            r['reason'] = reason
        self.results.append(r)
        self.emit('waypoint_result', **r)

    # ---------- services ----------
    def srv_add(self, req, res):
        w = req.waypoint
        res.success, res.message = self.queue.add(Waypoint(w.name, w.x, w.y, w.yaw), req.index)
        self.emit('waypoints_changed', op='add', ok=res.success, queue=self.queue.names())
        return res

    def srv_remove(self, req, res):
        if self.active is not None and req.name == self.active.name:
            res.success, res.message = True, f'cancelling active waypoint {req.name}'
            self.results.append({'name': req.name, 'outcome': 'removed'})
            self.active = None
            self.retry_at = None
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
        else:
            res.success, res.message = self.queue.remove(req.name)
        self.emit('waypoints_changed', op='remove', ok=res.success, queue=self.queue.names())
        return res

    def srv_reorder(self, req, res):
        res.success, res.message = self.queue.reorder(list(req.order))
        self.emit('waypoints_changed', op='reorder', ok=res.success, queue=self.queue.names())
        return res

    def srv_list(self, req, res):
        res.remaining = [WaypointMsg(name=w.name, x=w.x, y=w.y, yaw=w.yaw)
                         for w in self.queue.items]
        res.active = self.active.name if self.active else ''
        res.state = self.state
        res.results = [json.dumps(r) for r in self.results]
        return res

    def srv_start(self, req, res):
        if self.state == 'RUNNING':
            res.success, res.message = False, 'already running'
        else:
            self.start_mission()
            res.success, res.message = True, 'mission started'
        return res

    def srv_cancel(self, req, res):
        if self.state != 'RUNNING':
            res.success, res.message = False, f'not running (state {self.state})'
            return res
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.state = 'CANCELLED'
        self.finish('CANCELLED')
        res.success, res.message = True, 'mission cancelled'
        return res


def main():
    rclpy.init()
    node = WaypointManager()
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
