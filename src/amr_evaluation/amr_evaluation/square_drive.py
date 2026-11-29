"""square_drive: drive an open-loop square for the EKF vs raw wheel odometry test.

    ros2 run amr_evaluation square_drive --ros-args -p use_sim_time:=true \
        --params-file $(ros2 pkg prefix amr_evaluation)/share/amr_evaluation/config/metrics.yaml

For each of 4 x laps sides: drive forward side/speed seconds, then turn left pi/2 at
turn_rate. Then publish zero for stop_hold seconds, log SQUARE_DONE and exit.
The timetable is in square_pattern.py (pure, tested). Uses sim time: the clock starts with
the first /clock message, so the pattern starts start_delay seconds after that.

Publishes cmd_topic (default /cmd_vel, so the command still passes the safety gate) and
{"event": "square_start"/"square_done"} on events_topic, so the run shows up in events.csv.
"""

import json

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from amr_evaluation.square_pattern import command_at, square_segments, total_duration


class SquareDrive(Node):

    def __init__(self):
        super().__init__('square_drive')
        self.declare_parameters('', [
            ('side', 2.0),           # m
            ('speed', 0.3),          # m/s
            ('turn_rate', 0.5),      # rad/s
            ('laps', 2),
            ('rate', 20.0),          # Hz
            ('start_delay', 1.0),    # s after the clock starts, so the logger is ready
            ('stop_hold', 1.0),      # s of zero commands at the end
            ('cmd_topic', '/cmd_vel'),
            ('events_topic', '/mission/events'),
        ])
        gp = self.get_parameter
        self.segments = square_segments(gp('side').value, gp('speed').value,
                                        gp('turn_rate').value, gp('laps').value)
        self.start_delay = gp('start_delay').value
        self.stop_hold = gp('stop_hold').value
        self.cmd_pub = self.create_publisher(Twist, gp('cmd_topic').value, 10)
        self.event_pub = self.create_publisher(String, gp('events_topic').value, 10)
        self.t_start = None   # sim time when the pattern starts
        self.t_end = None     # sim time when the pattern finished
        self.started = False  # square_start event sent
        self.done = False
        self.create_timer(1.0 / gp('rate').value, self.on_timer)
        self.get_logger().info(
            f"square_drive: {gp('laps').value} laps of {gp('side').value} m at "
            f"{gp('speed').value} m/s, turns at {gp('turn_rate').value} rad/s, "
            f'{total_duration(self.segments):.1f} s, on {gp("cmd_topic").value}')

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def event(self, name):
        data = json.dumps({'event': name, 't': round(self.now_sec(), 3)})
        self.event_pub.publish(String(data=data))

    def on_timer(self):
        now = self.now_sec()
        if now <= 0.0:          # sim time: no /clock yet
            return
        if self.t_start is None:
            self.t_start = now + self.start_delay
            return
        if now < self.t_start:
            self.publish(0.0, 0.0)
            return
        if self.t_end is None:
            cmd = command_at(self.segments, now - self.t_start)
            if cmd is not None:
                if not self.started:
                    self.started = True
                    self.event('square_start')
                self.publish(*cmd)
                return
            self.t_end = now
        self.publish(0.0, 0.0)
        if now - self.t_end >= self.stop_hold and not self.done:
            self.done = True
            self.event('square_done')
            self.get_logger().info('SQUARE_DONE')


def main(args=None):
    rclpy.init(args=args)
    node = SquareDrive()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:   # Humble: SIGINT can invalidate the context mid-spin (RCLError)
        if rclpy.ok():
            raise
    finally:
        try:
            node.publish(0.0, 0.0)   # never leave the robot running the last command
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
