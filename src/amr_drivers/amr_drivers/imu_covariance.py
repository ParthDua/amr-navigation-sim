"""imu_covariance: republishes /imu/data_raw as /imu/data with honest covariances.

The ros_gz bridge leaves the IMU covariance matrices at zero, which tells the EKF the gyro is
PERFECT, so it would trust it completely. A real BNO055 driver fills them in from the datasheet.
This node does the same, using the noise values the simulated sensor actually has
(amr_description/config/robot.yaml: gyro 0.0024 rad/s, accel 0.0147 m/s^2).
Orientation is marked "not provided" (covariance[0] = -1, the sensor_msgs/Imu convention), because
Gazebo's orientation output is noise-free and we do not use it.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuCovariance(Node):
    def __init__(self):
        super().__init__('imu_covariance')
        self.declare_parameters('', [('gyro_stddev', 0.0024), ('accel_stddev', 0.0147)])
        g = self.get_parameter('gyro_stddev').value
        a = self.get_parameter('accel_stddev').value
        self.gyro_cov = [g * g, 0.0, 0.0, 0.0, g * g, 0.0, 0.0, 0.0, g * g]
        self.accel_cov = [a * a, 0.0, 0.0, 0.0, a * a, 0.0, 0.0, 0.0, a * a]
        self.pub = self.create_publisher(Imu, 'imu/data', 50)
        self.create_subscription(Imu, 'imu/data_raw', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, msg: Imu):
        msg.angular_velocity_covariance = self.gyro_cov
        msg.linear_acceleration_covariance = self.accel_cov
        msg.orientation_covariance = [-1.0] + [0.0] * 8
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
