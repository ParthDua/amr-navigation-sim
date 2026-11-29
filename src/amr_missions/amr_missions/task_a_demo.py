"""task_a_demo: exercises the waypoint manager's RUNTIME services during the Task A run.

Scripted so the demo is reproducible (the same calls could be typed with `ros2 service call`):
  1. after add_at seconds: add waypoint D (unreachable: behind the corridor's south wall)
  2. after reorder_at seconds: reorder the remaining queue so D comes before C
  3. after each call: /waypoints/list, printed to the log
D then fails, and the blocked-waypoint policy decides what happens (retry -> skip by default).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from amr_interfaces.msg import Waypoint
from amr_interfaces.srv import AddWaypoint, ListWaypoints, ReorderWaypoints


class TaskADemo(Node):
    def __init__(self):
        super().__init__('task_a_demo')
        for n, d in [('add_at', 20.0), ('reorder_at', 25.0), ('blocked_name', 'D'),
                     ('blocked_xy', [6.75, -1.0]), ('reorder', ['D', 'C', 'Home'])]:
            self.declare_parameter(n, d)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.add_at, self.reorder_at = g('add_at'), g('reorder_at')
        self.name, self.xy, self.order = g('blocked_name'), g('blocked_xy'), list(g('reorder'))
        self.add = self.create_client(AddWaypoint, '/waypoints/add')
        self.reo = self.create_client(ReorderWaypoints, '/waypoints/reorder')
        self.lst = self.create_client(ListWaypoints, '/waypoints/list')
        self.t0, self.done_add, self.done_reorder = None, False, False
        self.create_timer(0.5, self.tick)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:
            return
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        if not self.done_add and t >= self.add_at and self.add.service_is_ready():
            self.done_add = True
            req = AddWaypoint.Request(waypoint=Waypoint(name=self.name, x=self.xy[0],
                                                         y=self.xy[1], yaw=0.0), index=-1)
            self.add.call_async(req).add_done_callback(lambda f: self.report('add', f))
        if (self.done_add and not self.done_reorder and t >= self.reorder_at
                and self.reo.service_is_ready()):
            self.done_reorder = True
            self.reo.call_async(ReorderWaypoints.Request(order=self.order)).add_done_callback(
                lambda f: self.report('reorder', f))

    def report(self, what, future):
        r = future.result()
        self.get_logger().info(f'DEMO {what}: success={r.success} {r.message}')
        self.lst.call_async(ListWaypoints.Request()).add_done_callback(self.report_list)

    def report_list(self, future):
        r = future.result()
        self.get_logger().info(f'DEMO list: active={r.active} remaining='
                               f'{[w.name for w in r.remaining]} state={r.state}')


def main():
    rclpy.init()
    node = TaskADemo()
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
