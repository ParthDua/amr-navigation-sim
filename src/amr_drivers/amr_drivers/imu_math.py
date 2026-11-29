"""Gyro bias calibration at rest (pure Python, no ROS; tested in test/test_imu_math.py).

A MEMS gyro reads a small constant offset (bias) even when still. Integrated, a bias b gives a
heading error of b * t: 0.0013 rad/s is 16 degrees in 210 s. robot_localization does not
estimate IMU bias, so we remove it before the EKF: average the first N samples while the robot
is known to be still (at start-up, before any motion command), then subtract that average.
"""


class GyroBiasEstimator:
    def __init__(self, n_samples):
        self.n = n_samples
        self.count = 0
        self.sum = [0.0, 0.0, 0.0]
        self.bias = None            # (bx, by, bz) once calibrated

    @property
    def ready(self):
        return self.bias is not None

    def add(self, wx, wy, wz):
        """Add one sample taken at rest. Returns True when calibration has just finished."""
        if self.ready:
            return False
        for i, v in enumerate((wx, wy, wz)):
            self.sum[i] += v
        self.count += 1
        if self.count >= self.n:
            self.bias = tuple(s / self.count for s in self.sum)
            return True
        return False

    def correct(self, wx, wy, wz):
        bx, by, bz = self.bias
        return wx - bx, wy - by, wz - bz
