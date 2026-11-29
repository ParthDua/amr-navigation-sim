"""wheel_odometry: noisy wheel odometry from the simulated wheel encoders.

Gazebo's DiffDrive odometry is perfect, which the brief does not allow. This node reads the wheel
joint angles (/joint_states, like encoder counts), adds a systematic radius error and random slip
(odometry_math.noisy_wheel_distance), integrates the diff-drive equations, and publishes
/odom/wheel. It does NOT publish TF: the EKF fuses this with the IMU and owns odom->base_footprint.
"""
import math
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from amr_drivers.odometry_math import Pose2D, integrate, noisy_wheel_distance


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        p = self.declare_parameters('', [
            ('left_joint', 'left_wheel_joint'),
            ('right_joint', 'right_wheel_joint'),
            ('wheel_radius', 0.08),
            ('wheel_separation', 0.46),
            ('left_radius_error', 0.0),
            ('right_radius_error', 0.0),
            ('slip_stddev_per_sqrt_m', 0.0),
            ('seed', 1),
            ('publish_rate', 50.0),
            ('odom_frame', 'odom'),
            ('base_frame', 'base_footprint'),
            ('twist_linear_variance', 0.0025),
            ('twist_angular_variance', 0.01),
            ('pose_variance', 0.05),
        ])
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.left_joint, self.right_joint = g('left_joint'), g('right_joint')
        self.radius, self.sep = g('wheel_radius'), g('wheel_separation')
        self.err_l, self.err_r = g('left_radius_error'), g('right_radius_error')
        self.slip = g('slip_stddev_per_sqrt_m')
        self.rng = random.Random(g('seed'))  # fixed seed -> reproducible runs
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.var_v, self.var_w, self.var_pose = (g('twist_linear_variance'),
                                                 g('twist_angular_variance'), g('pose_variance'))

        self.pose = Pose2D()
        self.latest = None        # latest (left_angle, right_angle) from /joint_states
        self.last_angles = None   # angles used at the previous integration step
        self.last_time = None

        # /joint_states arrives at ~1 kHz (every physics step). Joint angles are absolute, so we can
        # integrate at a lower fixed rate from the angle differences without losing anything.
        self.create_subscription(JointState, 'joint_states', self.on_joints, 50)
        self.pub = self.create_publisher(Odometry, 'odom/wheel', 10)
        self.create_timer(1.0 / g('publish_rate'), self.step)

    def on_joints(self, msg: JointState):
        try:
            il, ir = msg.name.index(self.left_joint), msg.name.index(self.right_joint)
        except ValueError:
            return
        self.latest = (msg.position[il], msg.position[ir])

    def step(self):
        if self.latest is None:
            return
        now = self.get_clock().now()
        if self.last_angles is None:
            self.last_angles, self.last_time = self.latest, now
            return
        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        d_left = noisy_wheel_distance(self.latest[0] - self.last_angles[0], self.radius,
                                      self.err_l, self.slip, self.rng)
        d_right = noisy_wheel_distance(self.latest[1] - self.last_angles[1], self.radius,
                                       self.err_r, self.slip, self.rng)
        self.pose, ds, dtheta = integrate(self.pose, d_left, d_right, self.sep)
        self.last_angles, self.last_time = self.latest, now

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.pose.x
        msg.pose.pose.position.y = self.pose.y
        msg.pose.pose.orientation = yaw_to_quaternion(self.pose.theta)
        msg.twist.twist.linear.x = ds / dt
        msg.twist.twist.angular.z = dtheta / dt
        # Row-major 6x6 (x, y, z, roll, pitch, yaw). Unused axes get a large variance.
        big = 1e3
        msg.pose.covariance = [0.0] * 36
        for i, v in enumerate([self.var_pose, self.var_pose, big, big, big, self.var_pose]):
            msg.pose.covariance[i * 7] = v
        msg.twist.covariance = [0.0] * 36
        for i, v in enumerate([self.var_v, self.var_v, big, big, big, self.var_w]):
            msg.twist.covariance[i * 7] = v
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = WheelOdometry()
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
