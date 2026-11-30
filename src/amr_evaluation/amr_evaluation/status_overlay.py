"""status_overlay: show the safety-gate state and the latest mission event as text in RViz.

Inputs:  /safety/status (std_msgs/String, JSON from safety_gate), /mission/events (std_msgs/String,
         JSON from the mission nodes and the dynamic-obstacle monitor), TF <frame> -> base_frame.
Output:  /viz/status (visualization_msgs/MarkerArray): two TEXT_VIEW_FACING markers next to the
         robot. Line 1 = gate state (coloured), line 2 = latest event (shown for event_seconds).
For demos and recordings only; nothing else depends on it. Parameters: config/metrics.yaml,
section status_overlay. The text comes from status_text.py.
"""
import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from amr_evaluation.status_text import event_text, state_colour, state_text


class StatusOverlay(Node):
    def __init__(self):
        super().__init__('status_overlay')
        self.declare_parameter('frames', Parameter.Type.STRING_ARRAY)   # first one with TF wins
        self.declare_parameter('base_frame', Parameter.Type.STRING)
        for n in ('rate', 'text_size', 'offset_y', 'line_gap', 'event_seconds'):
            self.declare_parameter(n, Parameter.Type.DOUBLE)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frames, self.base = list(g('frames')), g('base_frame')
        self.size, self.dy, self.gap = g('text_size'), g('offset_y'), g('line_gap')
        self.event_seconds = g('event_seconds')
        self.state, self.event, self.event_t = None, None, None
        self.tf = Buffer()
        # No spin thread: lookups never wait, so the node's own executor can receive TF.
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(String, '/safety/status', self.on_status, 10)
        self.create_subscription(String, '/mission/events', self.on_event, 50)
        self.pub = self.create_publisher(MarkerArray, '/viz/status', 10)
        self.create_timer(1.0 / g('rate'), self.tick)

    def on_status(self, msg):
        try:
            self.state = json.loads(msg.data).get('state')
        except ValueError:
            pass

    def on_event(self, msg):
        try:
            text = event_text(json.loads(msg.data))
        except (ValueError, AttributeError):
            return
        if text:
            self.event, self.event_t = text, self.get_clock().now()

    def robot_xy(self):
        for f in self.frames:
            try:
                t = self.tf.lookup_transform(f, self.base, Time()).transform.translation
                return f, t.x, t.y
            except TransformException:
                continue
        return None

    def marker(self, frame, mid, x, y, text, rgb):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'status', mid, Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 1.0
        m.pose.orientation.w = 1.0
        m.scale.z = self.size
        m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], 1.0
        m.text = text
        return m

    def tick(self):
        pose = self.robot_xy()
        if pose is None or self.state is None:
            return
        frame, x, y = pose
        out = MarkerArray()
        out.markers.append(self.marker(frame, 0, x, y + self.dy, state_text(self.state),
                                       state_colour(self.state)))
        ev = self.event
        if ev and (self.get_clock().now() - self.event_t).nanoseconds * 1e-9 > self.event_seconds:
            ev = None
        if ev:
            out.markers.append(self.marker(frame, 1, x, y + self.dy + self.gap, ev,
                                           (1.0, 1.0, 1.0)))
        else:   # delete, never send blank text: RViz (Ogre) aborts on an empty text buffer
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.action = frame, 'status', 1, Marker.DELETE
            out.markers.append(m)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = StatusOverlay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:   # Humble: SIGINT can invalidate the context mid-spin (RCLError)
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
