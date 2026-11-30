"""safety_gate: last check between the planner and the wheels.

    /cmd_vel (Nav2 or teleop) --> [safety_gate] --> /cmd_vel_safe --> bridge --> Gazebo

Every 1/rate seconds a timer collects the latest command, ultrasonic ranges and LiDAR
age, asks safety_logic.decide() what is safe, and publishes the answer. The timer always
publishes (zero when stopping) because Gazebo's diff drive keeps executing the last
command it received.

Ages are measured with the node clock (sim time in the real system) against the time
each message was RECEIVED, not its header stamp.

Publishes:
  /cmd_vel_safe    geometry_msgs/Twist   the command after the safety rules
  /safety/status   std_msgs/String       compact JSON: state, reason, front_min, rear_min, scan_age
  /safety/stopped  std_msgs/Bool         true while a STOP_* state is active
"""

import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, String

from amr_safety.safety_logic import (OK, IDLE, SafetyParams, decide, is_stale, is_stop_state,
                                     range_reading_to_gap)


class SafetyGate(Node):

    def __init__(self):
        super().__init__('safety_gate')

        # --- Parameters: declared by TYPE only, so every value must come from
        # config/safety.yaml (no numbers hidden in the code). A missing value raises
        # ParameterUninitializedException at start-up. ---
        for name in ('rate', 'stop_distance', 'slow_distance', 'scan_timeout',
                     'range_timeout', 'cmd_timeout', 'release_margin',
                     'dynamic_hold_timeout', 'backoff_speed'):
            self.declare_parameter(name, Parameter.Type.DOUBLE)
        for name in ('front_range_topics', 'rear_range_topics'):
            self.declare_parameter(name, Parameter.Type.STRING_ARRAY)

        gp = self.get_parameter
        self.params = SafetyParams(
            stop_distance=gp('stop_distance').value,
            slow_distance=gp('slow_distance').value,
            scan_timeout=gp('scan_timeout').value,
            range_timeout=gp('range_timeout').value,
            cmd_timeout=gp('cmd_timeout').value,
            release_margin=gp('release_margin').value,
            backoff_speed=gp('backoff_speed').value,
        )
        self.params.validate()   # crash early on nonsense config
        rate = gp('rate').value
        if rate <= 0.0:
            raise ValueError('rate must be > 0')
        front_topics = list(gp('front_range_topics').value)
        rear_topics = list(gp('rear_range_topics').value)

        # --- Latest inputs. A receive time of None means "never received". ---
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.cmd_time = None
        self.scan_time = None
        # topic -> [gap in metres, receive time]
        self.ranges = {t: [math.inf, None] for t in front_topics + rear_topics}
        self.front_topics = front_topics
        self.hold = False          # last /safety/dynamic_hold and when it arrived
        self.hold_time = None
        self.hold_timeout = gp('dynamic_hold_timeout').value
        self.backoff = False       # last /safety/dynamic_backoff and when it arrived
        self.backoff_time = None
        self.rear_topics = rear_topics

        # --- Subscriptions. Sensors use best-effort "sensor data" QoS, which also
        # accepts reliable publishers. Commands use the default reliable QoS. ---
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, '/safety/dynamic_hold', self.on_hold, 10)
        self.create_subscription(Bool, '/safety/dynamic_backoff', self.on_backoff, 10)
        for topic in self.ranges:
            self.create_subscription(
                Range, topic, lambda msg, t=topic: self.on_range(t, msg),
                qos_profile_sensor_data)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.status_pub = self.create_publisher(String, '/safety/status', 10)
        self.stopped_pub = self.create_publisher(Bool, '/safety/stopped', 10)

        self.state = None   # last state, to log only on changes
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            f'safety_gate up: stop {self.params.stop_distance} m, slow '
            f'{self.params.slow_distance} m, scan timeout {self.params.scan_timeout} s, '
            f'{rate} Hz')

    # ---------- callbacks: just remember the value and when it arrived ----------

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        self.cmd_vx = msg.linear.x
        self.cmd_wz = msg.angular.z
        self.cmd_time = self.now_sec()

    def on_hold(self, msg):
        self.hold = msg.data
        self.hold_time = self.now_sec()

    def on_backoff(self, msg):
        self.backoff = msg.data
        self.backoff_time = self.now_sec()

    def on_scan(self, _msg):
        self.scan_time = self.now_sec()

    def on_range(self, topic, msg):
        gap = range_reading_to_gap(msg.range)
        if gap is None:        # NaN: ignore; the sensor goes stale if it keeps doing this
            return
        self.ranges[topic] = [gap, self.now_sec()]

    # ---------- helpers ----------

    @staticmethod
    def age(now, stamp):
        return None if stamp is None else now - stamp

    def side(self, topics, now):
        """Closest gap and the age of the OLDEST reading for one side (front or rear)."""
        if not topics:
            return math.inf, None
        gaps = [self.ranges[t][0] for t in topics]
        ages = [self.age(now, self.ranges[t][1]) for t in topics]
        oldest = None if any(a is None for a in ages) else max(ages)
        return min(gaps), oldest

    # ---------- the 20 Hz decision ----------

    def on_timer(self):
        now = self.now_sec()
        front_min, front_age = self.side(self.front_topics, now)
        rear_min, rear_age = self.side(self.rear_topics, now)
        scan_age = self.age(now, self.scan_time)

        vx, wz, state, reason = decide(
            self.cmd_vx, self.cmd_wz, self.age(now, self.cmd_time),
            front_min, rear_min, scan_age, front_age, rear_age, self.params, self.state,
            dynamic_hold=self.hold and not is_stale(self.age(now, self.hold_time),
                                                    self.hold_timeout),
            dynamic_backoff=self.backoff and not is_stale(self.age(now, self.backoff_time),
                                                          self.hold_timeout))

        out = Twist()
        out.linear.x = float(vx)
        out.angular.z = float(wz)
        self.cmd_pub.publish(out)

        def num(x):   # JSON has no inf/NaN; use null for "none / never"
            return None if x is None or not math.isfinite(x) else round(x, 3)

        self.status_pub.publish(String(data=json.dumps({
            'state': state, 'reason': reason, 'front_min': num(front_min),
            'rear_min': num(rear_min), 'scan_age': num(scan_age)},
            separators=(',', ':'))))
        self.stopped_pub.publish(Bool(data=is_stop_state(state)))

        if state != self.state:
            msg = f'[t={now:.2f}s] safety {self.state} -> {state}: {reason}'
            if state in (OK, IDLE):
                self.get_logger().info(msg)
            else:
                self.get_logger().warn(msg)
            self.state = state

    def publish_zero(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = SafetyGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C / launch SIGINT
        pass
    except Exception:   # Humble: SIGINT can invalidate the context mid-spin (RCLError)
        if rclpy.ok():
            raise
    finally:
        try:
            node.publish_zero()   # leave the robot stopped, not running the last command
        except Exception:         # context may already be shut down on Ctrl-C
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
