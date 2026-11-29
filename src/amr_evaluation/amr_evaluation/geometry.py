"""Pure geometry for the evaluation package (no ROS imports, unit-tested).

Three jobs:
  1. Angles:     quaternion -> yaw, wrapping an angle into (-pi, pi].
  2. Frames:     express a ground-truth (world) pose in the odom frame, using the spawn pose.
  3. Clearance:  shortest distance from LiDAR points to the robot's footprint rectangle.

Frames used here:
  world          Gazebo's fixed frame. /ground_truth/odom and /amcl_pose (map = world) live here.
  odom           Starts at the robot's spawn pose. /odom/wheel and /odometry/filtered live here.
  base_footprint The robot body frame on the ground: x forward, y left.
  lidar_link     The LiDAR: at (+0.25, 0) in base_footprint, not rotated.
"""

import math

# Robot footprint in base_footprint (metres): x_min, x_max, y_min, y_max.
FOOTPRINT = (-0.12, 0.48, -0.25, 0.25)
# Position of lidar_link in base_footprint (metres). No rotation between them.
LIDAR_OFFSET = (0.25, 0.0)


# ----------------------------------------------------------------- angles

def wrap_angle(a):
    """Wrap an angle (radians) into (-pi, pi]. Example: 3*pi/2 -> -pi/2."""
    a = math.atan2(math.sin(a), math.cos(a))
    # atan2 returns [-pi, pi]; map -pi to +pi so the range is (-pi, pi].
    return math.pi if a == -math.pi else a


def quat_to_yaw(x, y, z, w):
    """Yaw (rotation about z) of a quaternion. Correct for any rotation, not only flat ones."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


# ----------------------------------------------------------------- frames

def world_to_odom(x, y, yaw, x0, y0, yaw0):
    """Express a world-frame pose in the odom frame.

    The odom frame is the robot's spawn pose (x0, y0, yaw0) in the world. To go from world
    to odom: subtract the spawn position, then rotate by -yaw0.

        dx, dy = x - x0, y - y0
        x_odom =  cos(yaw0) * dx + sin(yaw0) * dy
        y_odom = -sin(yaw0) * dx + cos(yaw0) * dy
        yaw_odom = wrap(yaw - yaw0)
    """
    dx, dy = x - x0, y - y0
    c, s = math.cos(yaw0), math.sin(yaw0)
    return c * dx + s * dy, -s * dx + c * dy, wrap_angle(yaw - yaw0)


# ----------------------------------------------------------------- clearance

def point_to_rect_distance(px, py, rect=FOOTPRINT):
    """Shortest distance from point (px, py) to an axis-aligned rectangle; 0 if inside or on it.

    How far the point is OUTSIDE the rectangle along x (0 if it is between x_min and x_max),
    the same along y, then Pythagoras. Beside an edge one of the two is 0 (straight distance
    to the edge); off a corner both are > 0 (distance to the corner).
    """
    x_min, x_max, y_min, y_max = rect
    dx = max(x_min - px, 0.0, px - x_max)
    dy = max(y_min - py, 0.0, py - y_max)
    return math.hypot(dx, dy)


def scan_points(ranges, angle_min, angle_increment, range_min, range_max,
                lidar_offset=LIDAR_OFFSET):
    """Turn LaserScan ranges into (x, y) points in base_footprint.

    Beam i points at angle_min + i * angle_increment in lidar_link. Its hit point is
    (r cos a, r sin a) in lidar_link; adding the LiDAR offset gives base_footprint
    (no rotation between the frames).
    Readings that are NaN, inf, below range_min or above range_max are skipped:
    they are "no return" or invalid, not obstacles.
    """
    ox, oy = lidar_offset
    points = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i * angle_increment
        points.append((ox + r * math.cos(a), oy + r * math.sin(a)))
    return points


def min_footprint_clearance(ranges, angle_min, angle_increment, range_min, range_max,
                            rect=FOOTPRINT, lidar_offset=LIDAR_OFFSET):
    """Closest approach: the smallest distance from any valid scan point to the footprint.

    Returns math.inf if the scan has no valid points (nothing within range).
    """
    best = math.inf
    for px, py in scan_points(ranges, angle_min, angle_increment, range_min, range_max,
                              lidar_offset):
        d = point_to_rect_distance(px, py, rect)
        if d < best:
            best = d
    return best
