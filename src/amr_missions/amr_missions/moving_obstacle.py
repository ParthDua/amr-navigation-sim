"""moving_obstacle: drives the Gazebo `moving_box` back and forth across the robot's route.

Publishes a velocity on /moving_box/cmd_vel; the Task A launch bridges it to the Gazebo topic
/model/moving_box/cmd_vel, where the box's VelocityControl system applies it. The direction
flips every half_period seconds (sim time), so the box oscillates along one axis.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node


class MovingObstacle(Node):
    def __init__(self):
        super().__init__('moving_obstacle')
        self.declare_parameter('speed', 0.3)         # m/s
        self.declare_parameter('half_period', 6.0)   # s in one direction
        self.declare_parameter('axis', 'x')          # 'x' or 'y' (body = world, box not rotated)
        self.declare_parameter('start_delay', 0.0)   # s of sim time before it starts moving
        self.speed = self.get_parameter('speed').value
        self.half = self.get_parameter('half_period').value
        self.axis = self.get_parameter('axis').value
        self.delay = self.get_parameter('start_delay').value
        self.pub = self.create_publisher(Twist, '/moving_box/cmd_vel', 10)
        self.t0 = None
        self.create_timer(0.1, self.tick)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:
            return                 # sim clock not running yet
        if self.t0 is None:
            self.t0 = now + self.delay
        cmd = Twist()
        if now >= self.t0:
            forward = int((now - self.t0) // self.half) % 2 == 0
            v = self.speed if forward else -self.speed
            if self.axis == 'x':
                cmd.linear.x = v
            else:
                cmd.linear.y = v
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = MovingObstacle()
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
