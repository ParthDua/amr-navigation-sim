"""ultrasonic_to_range: turns each simulated ultrasonic ray fan into a sensor_msgs/Range.

Fortress has no sonar sensor, so each ultrasonic is a 5 x 3 gpu_lidar fan spread over the beam
cone. A real ultrasonic sensor reports only the distance to the FIRST echo anywhere in its cone,
so we report the closest ray. Nothing in range -> max_range (what the Nav2 range layer expects
for "clear").
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Range
from sensor_msgs_py import point_cloud2

from amr_drivers.range_math import closest_range


class UltrasonicToRange(Node):
    def __init__(self):
        super().__init__('ultrasonic_to_range')
        p = self.declare_parameters('', [
            ('sensors', ['us_front_left', 'us_front_right', 'us_rear_left', 'us_rear_right']),
            ('input_topic_format', '/ultrasonic/{name}/scan/points'),
            ('output_topic_format', '/ultrasonic/{name}/range'),
            ('field_of_view', 0.52),
            ('min_range', 0.02),
            ('max_range', 4.0),
        ])
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.fov, self.min_r, self.max_r = g('field_of_view'), g('min_range'), g('max_range')
        self.pubs = {}
        for name in g('sensors'):
            self.pubs[name] = self.create_publisher(
                Range, g('output_topic_format').format(name=name), 10)
            self.create_subscription(PointCloud2, g('input_topic_format').format(name=name),
                                     lambda msg, n=name: self.on_cloud(n, msg),
                                     qos_profile_sensor_data)

    def on_cloud(self, name: str, cloud: PointCloud2):
        pts = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        r = Range()
        r.header = cloud.header
        r.radiation_type = Range.ULTRASOUND
        r.field_of_view = self.fov
        r.min_range = self.min_r
        r.max_range = self.max_r
        r.range = closest_range(((float(p[0]), float(p[1]), float(p[2])) for p in pts),
                                self.min_r, self.max_r)
        self.pubs[name].publish(r)


def main():
    rclpy.init()
    node = UltrasonicToRange()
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
