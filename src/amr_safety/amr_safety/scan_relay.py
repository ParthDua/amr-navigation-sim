"""scan_relay: passes /scan_raw through to /scan, unless a LiDAR dropout fault is active.

    bridge --> /scan_raw --> [scan_relay] --> /scan --> Nav2, SLAM/AMCL, safety_gate

Fault injection (two ways):
  1. Service /fault/lidar_dropout (std_srvs/SetBool):
        ros2 service call /fault/lidar_dropout std_srvs/srv/SetBool "{data: true}"   # start
        ros2 service call /fault/lidar_dropout std_srvs/srv/SetBool "{data: false}"  # end
     data: false ends ANY dropout, including a scheduled one (it cancels the schedule).
  2. Schedule, for a reproducible demo: parameters dropout_start_sec and
     dropout_duration_sec. The dropout runs from dropout_start_sec to
     dropout_start_sec + dropout_duration_sec, counted from the first /scan_raw message
     (so sim time is already running). Both must be >= 0 / > 0 to enable; -1 = off.

During a dropout nothing is published on /scan, exactly like a disconnected sensor.
Times use the node clock (sim time in the real system).
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool


class ScanRelay(Node):

    def __init__(self):
        super().__init__('scan_relay')
        # Declared by type only: values come from config/safety.yaml (-1 = disabled).
        self.declare_parameter('dropout_start_sec', Parameter.Type.DOUBLE)
        self.declare_parameter('dropout_duration_sec', Parameter.Type.DOUBLE)
        self.start_sec = float(self.get_parameter('dropout_start_sec').value)
        self.duration_sec = float(self.get_parameter('dropout_duration_sec').value)
        self.schedule_on = self.start_sec >= 0.0 and self.duration_sec > 0.0

        self.manual = False          # set by the service
        self.first_scan_sec = None   # reference time for the schedule
        self.active = False          # last reported dropout state, for logging
        self.dropped = 0             # scans swallowed during the current dropout

        self.pub = self.create_publisher(
            LaserScan, '/scan', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.create_service(SetBool, '/fault/lidar_dropout', self.on_service)

        if self.schedule_on:
            self.get_logger().info(
                f'scheduled LiDAR dropout: {self.start_sec:.1f} s after first scan, '
                f'for {self.duration_sec:.1f} s')
        else:
            self.get_logger().info('scan_relay up, no scheduled dropout')

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def scheduled_active(self, now):
        if not self.schedule_on or self.first_scan_sec is None:
            return False
        t = now - self.first_scan_sec
        return self.start_sec <= t < self.start_sec + self.duration_sec

    def update(self, now, why):
        """Work out whether a dropout is active and log when that changes."""
        active = self.manual or self.scheduled_active(now)
        if active and not self.active:
            self.dropped = 0
            self.get_logger().warn(f'[t={now:.2f}s] FAULT START: LiDAR dropout ({why})')
        elif not active and self.active:
            self.get_logger().info(
                f'[t={now:.2f}s] FAULT END: LiDAR dropout ({why}), '
                f'{self.dropped} scans dropped')
        self.active = active
        return active

    def on_scan(self, msg):
        now = self.now_sec()
        if self.first_scan_sec is None:
            self.first_scan_sec = now
        if self.update(now, 'schedule' if not self.manual else 'service'):
            self.dropped += 1
            return
        self.pub.publish(msg)

    def on_service(self, request, response):
        now = self.now_sec()
        self.manual = bool(request.data)
        if not request.data and self.schedule_on:
            self.schedule_on = False   # "false" ends any dropout, including a scheduled one
        self.update(now, 'service')
        response.success = True
        response.message = 'dropout started' if self.active else 'dropout ended'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ScanRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C / launch SIGINT
        pass
    except Exception:   # Humble: SIGINT can invalidate the context mid-spin (RCLError)
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
