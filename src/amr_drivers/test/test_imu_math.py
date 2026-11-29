import random

import pytest

from amr_drivers.imu_math import GyroBiasEstimator


def test_not_ready_until_n_samples():
    est = GyroBiasEstimator(3)
    assert not est.add(0.1, 0.0, 0.0)
    assert not est.add(0.1, 0.0, 0.0)
    assert est.add(0.1, 0.0, 0.0)          # third sample finishes calibration
    assert est.ready
    assert not est.add(5.0, 5.0, 5.0)      # later samples are ignored
    assert est.bias == pytest.approx((0.1, 0.0, 0.0))


def test_bias_removed_from_noisy_samples():
    rng = random.Random(1)
    bias, sigma = 0.0013, 0.0024           # rad/s: bias seen in a run, gyro noise of robot.yaml
    est = GyroBiasEstimator(200)            # 2 s at 100 Hz
    while not est.ready:
        est.add(0.0, 0.0, bias + rng.gauss(0.0, sigma))
    # Standard error of the mean = sigma / sqrt(200) = 0.00017 rad/s; allow 4 of those.
    assert est.bias[2] == pytest.approx(bias, abs=4 * sigma / 200 ** 0.5)
    assert est.correct(0.0, 0.0, 0.5 + bias)[2] == pytest.approx(0.5, abs=0.001)
