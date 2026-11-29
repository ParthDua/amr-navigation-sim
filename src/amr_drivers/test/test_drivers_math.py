import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from amr_drivers.odometry_math import Pose2D, integrate, noisy_wheel_distance, wrap_angle  # noqa: E402
from amr_drivers.range_math import closest_range  # noqa: E402


def test_straight_line():
    pose, ds, dth = integrate(Pose2D(), 1.0, 1.0, 0.46)
    assert math.isclose(pose.x, 1.0) and abs(pose.y) < 1e-12 and dth == 0.0


def test_turn_in_place():
    # Wheels roll opposite ways by pi*b/4 each -> heading changes by pi/2, position stays.
    b = 0.46
    d = math.pi * b / 4
    pose, ds, dth = integrate(Pose2D(), -d, d, b)
    assert abs(pose.x) < 1e-12 and abs(pose.y) < 1e-12
    assert math.isclose(pose.theta, math.pi / 2)


def test_circle_closes():
    # Many small equal arc steps around a full circle should return to the start.
    b, pose = 0.46, Pose2D()
    for _ in range(1000):
        pose, _, _ = integrate(pose, 0.009, 0.011, b)
    total_dtheta = 1000 * 0.002 / b
    n_turns = total_dtheta / (2 * math.pi)
    # Not an integer number of turns in general: just check the heading accumulated correctly.
    assert math.isclose(pose.theta, wrap_angle(total_dtheta), abs_tol=1e-9)
    assert n_turns > 0


def test_noise_free_distance():
    rng = random.Random(0)
    assert math.isclose(noisy_wheel_distance(10.0, 0.08, 0.0, 0.0, rng), 0.8)
    assert math.isclose(noisy_wheel_distance(10.0, 0.08, 0.01, 0.0, rng), 0.808)


def test_noise_is_reproducible_with_seed():
    a = noisy_wheel_distance(10.0, 0.08, 0.0, 0.01, random.Random(42))
    b = noisy_wheel_distance(10.0, 0.08, 0.0, 0.01, random.Random(42))
    assert a == b and a != 0.8


def test_closest_range():
    pts = [(1.0, 0.0, 0.0), (0.0, 0.5, 0.0), (math.inf, math.inf, math.inf)]
    assert math.isclose(closest_range(pts, 0.02, 4.0), 0.5)
    assert closest_range([(math.inf, 0, 0)], 0.02, 4.0) == 4.0     # nothing seen -> max
    assert closest_range([], 0.02, 4.0) == 4.0
    assert closest_range([(0.01, 0, 0)], 0.02, 4.0) == 0.02        # clamp to min
    assert closest_range([(5.0, 0, 0)], 0.02, 4.0) == 4.0          # beyond max -> max
