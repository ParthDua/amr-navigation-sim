"""Differential-drive odometry maths (no ROS), so it can be unit-tested and explained alone.

One step of dead reckoning from the distance each wheel rolled since the last step:
    ds     = (d_right + d_left) / 2          distance travelled by the axle centre
    dtheta = (d_right - d_left) / b          change of heading (b = wheel separation)
    x     += ds * cos(theta + dtheta / 2)    midpoint heading: exact for a circular arc to 2nd order
    y     += ds * sin(theta + dtheta / 2)
    theta += dtheta
"""
import math
import random
from dataclasses import dataclass


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0


def wrap_angle(a: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def integrate(pose: Pose2D, d_left: float, d_right: float, wheel_separation: float) -> tuple:
    """Advance pose by one odometry step. Returns (new_pose, ds, dtheta)."""
    ds = 0.5 * (d_right + d_left)
    dtheta = (d_right - d_left) / wheel_separation
    mid = pose.theta + 0.5 * dtheta
    new = Pose2D(pose.x + ds * math.cos(mid),
                 pose.y + ds * math.sin(mid),
                 wrap_angle(pose.theta + dtheta))
    return new, ds, dtheta


def noisy_wheel_distance(d_angle: float, radius: float, radius_error: float,
                         slip_stddev_per_sqrt_m: float, rng: random.Random) -> float:
    """Distance one wheel rolled, as a real encoder-based odometry would see it.

    Two error sources, both standard in odometry error models:
    - systematic: the believed radius is off by `radius_error` (fraction, e.g. 0.005 = 0.5 %),
      like a worn or mis-measured wheel. Unequal errors left/right make the heading drift.
    - random: slip / encoder noise, Gaussian with stddev growing with sqrt(distance), so the
      variance grows linearly with distance travelled (a random walk).
    """
    d = d_angle * radius * (1.0 + radius_error)
    if slip_stddev_per_sqrt_m > 0.0 and d != 0.0:
        d += rng.gauss(0.0, slip_stddev_per_sqrt_m * math.sqrt(abs(d)))
    return d
