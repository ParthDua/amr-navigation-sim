"""imu_covariance: republishes /imu/data_raw as /imu/data with honest covariances.

The ros_gz bridge leaves the IMU covariance matrices at zero, which tells the EKF the gyro is
PERFECT, so it would trust it completely. A real BNO055 driver fills them in from the datasheet.
This node does the same, using the noise values the simulated sensor actually has
(amr_description/config/robot.yaml: gyro 0.0024 rad/s, accel 0.0147 m/s^2).
Orientation is marked "not provided" (covariance[0] = -1, the sensor_msgs/Imu convention), because
Gazebo's orientation output is noise-free and we do not use it.

Gyro bias calibration: the simulated gyro has a constant bias (robot.yaml gyro_bias_stddev), and
the EKF does not estimate it. The first `bias_calibration_samples` gyro readings (2 s at 100 Hz,
taken at start-up while the robot is still) are averaged and subtracted from every later reading.
Nothing is published until calibration is done. See amr_drivers/imu_math.py.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from amr_drivers.imu_math import GyroBiasEstimator


class ImuCovariance(Node):
    def __init__(self):
        super().__init__('imu_covariance')
        self.declare_parameters('', [('gyro_stddev', 0.0024), ('accel_stddev', 0.0147),
                                     ('bias_calibration_samples', 200)])
        g = self.get_parameter('gyro_stddev').value
        a = self.get_parameter('accel_stddev').value
        self.gyro_cov = [g * g, 0.0, 0.0, 0.0, g * g, 0.0, 0.0, 0.0, g * g]
        self.accel_cov = [a * a, 0.0, 0.0, 0.0, a * a, 0.0, 0.0, 0.0, a * a]
        self.bias = GyroBiasEstimator(self.get_parameter('bias_calibration_samples').value)
        self.pub = self.create_publisher(Imu, 'imu/data', 50)
        self.create_subscription(Imu, 'imu/data_raw', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, msg: Imu):
        w = msg.angular_velocity
        if not self.bias.ready:
            if self.bias.add(w.x, w.y, w.z):
                self.get_logger().info('gyro bias (rad/s): x %.5f y %.5f z %.5f' % self.bias.bias)
            return
        w.x, w.y, w.z = self.bias.correct(w.x, w.y, w.z)
        msg.angular_velocity_covariance = self.gyro_cov
        msg.linear_acceleration_covariance = self.accel_cov
        msg.orientation_covariance = [-1.0] + [0.0] * 8
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuCovariance()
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
