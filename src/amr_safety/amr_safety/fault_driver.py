"""fault_driver: a deliberately "blind" driver for the fault demos.

Publishes a constant forward command on /cmd_vel for `duration` seconds, then zero. It ignores
all sensors, like a planner that has failed, so whatever stops the robot is the safety gate
(which sits between /cmd_vel and /cmd_vel_safe), not the planner.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node


class FaultDriver(Node):
    def __init__(self):
        super().__init__('fault_driver')
        for n, d in [('speed', 0.3), ('start_delay', 5.0), ('duration', 30.0), ('rate', 20.0)]:
            self.declare_parameter(n, d)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.speed, self.delay, self.duration = g('speed'), g('start_delay'), g('duration')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.t0 = None
        self.finished = False
        self.create_timer(1.0 / g('rate'), self.tick)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:
            return
        if self.t0 is None:
            self.t0 = now
            self.get_logger().info(f'fault_driver: forward {self.speed} m/s from t+{self.delay}s '
                                   f'for {self.duration}s, ignoring all sensors')
        t = now - self.t0
        cmd = Twist()
        if self.delay <= t < self.delay + self.duration:
            cmd.linear.x = self.speed
            self.pub.publish(cmd)
        elif t >= self.delay + self.duration:
            self.pub.publish(cmd)   # zero
            if not self.finished:
                self.finished = True
                self.get_logger().info('fault_driver: command window over')


def main():
    rclpy.init()
    node = FaultDriver()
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
