"""Unit tests for amr_evaluation.geometry (no ROS needed).

Run from the workspace root:  python3 -m pytest src/amr_evaluation/test -q
"""

import math
import os
import sys

import pytest

# Make `import amr_evaluation` work without colcon build / install.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from amr_evaluation.geometry import (FOOTPRINT, LIDAR_OFFSET, min_footprint_clearance,  # noqa: E402
                                     point_to_rect_distance, quat_to_yaw, scan_points,
                                     world_to_odom, wrap_angle)

approx = pytest.approx


# ---------------------------------------------------------------- the footprint itself

def test_footprint_constants_match_the_robot():
    assert FOOTPRINT == (-0.12, 0.48, -0.25, 0.25)
    assert LIDAR_OFFSET == (0.25, 0.0)


@pytest.mark.parametrize('p', [(0.0, 0.0), (0.3, 0.1), (-0.1, -0.2)])
def test_point_inside_is_zero(p):
    assert point_to_rect_distance(*p) == 0.0


@pytest.mark.parametrize('p', [(0.48, 0.0), (-0.12, 0.1), (0.2, 0.25), (0.0, -0.25)])
def test_point_on_edge_is_zero(p):
    assert point_to_rect_distance(*p) == 0.0


@pytest.mark.parametrize('p', [(0.48, 0.25), (0.48, -0.25), (-0.12, 0.25), (-0.12, -0.25)])
def test_point_on_corner_is_zero(p):
    assert point_to_rect_distance(*p) == 0.0


@pytest.mark.parametrize('p, d', [
    ((0.58, 0.0), 0.10),    # in front of the front edge
    ((-0.22, 0.0), 0.10),   # behind the rear edge
    ((0.0, 0.35), 0.10),    # left of the left edge
    ((0.3, -0.45), 0.20),   # right of the right edge
])
def test_point_beside_an_edge(p, d):
    assert point_to_rect_distance(*p) == approx(d)


def test_point_off_a_corner_uses_pythagoras():
    # 0.03 past the front edge and 0.04 past the left edge -> 3-4-5 triangle -> 0.05
    assert point_to_rect_distance(0.48 + 0.03, 0.25 + 0.04) == approx(0.05)
    assert point_to_rect_distance(-0.12 - 0.3, -0.25 - 0.4) == approx(0.5)


# ---------------------------------------------------------------- scan -> base_footprint

def test_scan_points_add_the_lidar_offset():
    # beams at 0, +90, 180 degrees, 1 m each
    pts = scan_points([1.0, 1.0, 1.0], 0.0, math.pi / 2, 0.05, 10.0)
    assert pts[0] == approx((1.25, 0.0))
    assert pts[1] == approx((0.25, 1.0), abs=1e-12)
    assert pts[2] == approx((-0.75, 0.0), abs=1e-12)


def test_clearance_front_uses_the_lidar_offset():
    # LiDAR at x=0.25, front edge at 0.48: a wall 0.33 m ahead of the LiDAR is 0.10 m
    # from the bumper (not 0.33, and not 0.33 - 0.48).
    assert min_footprint_clearance([0.33], 0.0, 0.0, 0.05, 10.0) == approx(0.10)


def test_clearance_behind_and_beside():
    # straight back: x = 0.25 - 0.47 = -0.22, rear edge -0.12 -> 0.10
    assert min_footprint_clearance([0.47], math.pi, 0.0, 0.05, 10.0) == approx(0.10)
    # straight left: (0.25, 0.35), left edge 0.25 -> 0.10
    assert min_footprint_clearance([0.35], math.pi / 2, 0.0, 0.05, 10.0) == approx(0.10)


def test_clearance_is_the_minimum_over_beams():
    ranges = [2.0, 0.35, 3.0, 0.47]   # 0, 90, 180, 270 degrees
    # 270 deg: (0.25, -0.47) -> 0.22 from the right edge; 90 deg -> 0.10 (the minimum)
    assert min_footprint_clearance(ranges, 0.0, math.pi / 2, 0.05, 10.0) == approx(0.10)


def test_invalid_readings_are_ignored():
    ranges = [float('inf'), float('nan'), 0.01, 12.0, 1.0]
    # 0.01 < range_min, 12 > range_max, inf/nan skipped; only 1.0 at angle 4*0.0 = 0 counts
    c = min_footprint_clearance(ranges, 0.0, 0.0, 0.05, 10.0)
    assert c == approx(1.25 - 0.48)


def test_no_valid_points_gives_inf():
    assert min_footprint_clearance([float('inf')] * 5, 0.0, 0.1, 0.05, 10.0) == math.inf
    assert min_footprint_clearance([], 0.0, 0.1, 0.05, 10.0) == math.inf


def test_point_inside_the_footprint_gives_zero():
    # 0.1 m ahead of the LiDAR = x 0.35, still on the robot
    assert min_footprint_clearance([0.1], 0.0, 0.0, 0.05, 10.0) == 0.0


# ---------------------------------------------------------------- angles and frames

@pytest.mark.parametrize('a, w', [(0.0, 0.0), (3 * math.pi / 2, -math.pi / 2),
                                  (-3 * math.pi / 2, math.pi / 2), (math.pi, math.pi),
                                  (-math.pi, math.pi), (7.0, 7.0 - 2 * math.pi)])
def test_wrap_angle(a, w):
    assert wrap_angle(a) == approx(w)


def test_quat_to_yaw():
    for yaw in (0.0, 0.5, -2.0, math.pi / 2):
        assert quat_to_yaw(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)) == approx(yaw)


def test_world_to_odom_identity_spawn():
    assert world_to_odom(1.0, 2.0, 0.3, 0.0, 0.0, 0.0) == approx((1.0, 2.0, 0.3))


def test_world_to_odom_spawn_pose_maps_to_origin():
    assert world_to_odom(3.0, -1.0, 2.0, 3.0, -1.0, 2.0) == approx((0.0, 0.0, 0.0), abs=1e-12)


def test_world_to_odom_rotated_spawn():
    # Spawned at (1, 2) facing world +y (yaw0 = 90 deg). One metre further along world +y
    # is one metre straight ahead: odom (1, 0), heading 0.
    assert world_to_odom(1.0, 3.0, math.pi / 2, 1.0, 2.0, math.pi / 2) == approx(
        (1.0, 0.0, 0.0), abs=1e-12)
    # One metre along world -x is the robot's left: odom (0, 1), heading +90 deg.
    assert world_to_odom(0.0, 2.0, math.pi, 1.0, 2.0, math.pi / 2) == approx(
        (0.0, 1.0, math.pi / 2), abs=1e-12)
