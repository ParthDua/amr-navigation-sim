"""Unit tests for amr_missions.coverage_math (run: python3 -m pytest src/amr_missions/test -q)."""

import math
import os
import sys

# Import the module straight from the source tree, no colcon build needed.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import pytest  # noqa: E402

from amr_missions.coverage_math import (  # noqa: E402
    boustrophedon_waypoints, compute_lanes, corridor_to_world, coverage_stats)

approx = pytest.approx


# ---------- compute_lanes ----------

def test_worked_example():
    plan = compute_lanes(2.0, 0.5, 0.10, 0.10)
    assert plan.usable_width == approx(1.3)
    assert plan.max_shift == approx(0.45)
    assert plan.n_lanes == 4
    assert plan.shift == approx(1.3 / 3)
    assert plan.offsets == approx((0.35, 0.78333333, 1.21666667, 1.65))
    # Last lane leaves exactly the clearance to the right wall.
    assert 2.0 - plan.offsets[-1] - 0.5 / 2 == approx(0.10)
    assert plan.actual_overlap == approx(1 - (1.3 / 3) / 0.5)


def test_three_lanes():
    # U = 1.5 - 0.2 - 0.5 = 0.8; 0.8 / 0.45 = 1.78 -> ceil 2 -> 3 lanes, s = 0.4.
    plan = compute_lanes(1.5, 0.5, 0.10, 0.10)
    assert plan.n_lanes == 3
    assert plan.shift == approx(0.4)
    assert plan.offsets == approx((0.35, 0.75, 1.15))


def test_exact_multiple_adds_no_extra_lane():
    # U = 1.6 - 0.2 - 0.5 = 0.9 = exactly 2 * s_max; in floats 0.9/0.45 is slightly > 2.
    plan = compute_lanes(1.6, 0.5, 0.10, 0.10)
    assert plan.n_lanes == 3
    assert plan.shift == approx(0.45)
    assert plan.actual_overlap == approx(0.10)


def test_overlap_changes_lane_count():
    # W = 2.0: o = 0.0 -> s_max 0.5, 1.3/0.5 = 2.6 -> 4 lanes.
    assert compute_lanes(2.0, 0.5, 0.0, 0.10).n_lanes == 4
    # o = 0.30 -> s_max 0.35, 1.3/0.35 = 3.71 -> 5 lanes.
    assert compute_lanes(2.0, 0.5, 0.30, 0.10).n_lanes == 5
    # W = 1.6: o = 0.0 -> 0.9/0.5 = 1.8 -> 3 lanes; o = 0.30 -> 0.9/0.35 = 2.57 -> 4 lanes.
    assert compute_lanes(1.6, 0.5, 0.0, 0.10).n_lanes == 3
    assert compute_lanes(1.6, 0.5, 0.30, 0.10).n_lanes == 4


def test_zero_usable_width_gives_single_centre_lane():
    # W = 2c + w exactly; 0.7 - 0.2 - 0.5 is a tiny negative float, must still be 1 lane.
    plan = compute_lanes(0.7, 0.5, 0.10, 0.10)
    assert plan.n_lanes == 1
    assert plan.shift == 0.0
    assert plan.offsets == approx((0.35,))
    assert plan.actual_overlap == 0.0


def test_too_narrow_raises():
    with pytest.raises(ValueError):
        compute_lanes(0.6, 0.5, 0.10, 0.10)


@pytest.mark.parametrize('args', [
    (0.0, 0.5, 0.1, 0.1),    # W <= 0
    (-1.0, 0.5, 0.1, 0.1),
    (2.0, 0.0, 0.1, 0.1),    # w <= 0
    (2.0, 0.5, -0.1, 0.1),   # o < 0
    (2.0, 0.5, 1.0, 0.1),    # o >= 1
    (2.0, 0.5, 0.1, -0.1),   # c < 0
])
def test_invalid_inputs_raise(args):
    with pytest.raises(ValueError):
        compute_lanes(*args)


@pytest.mark.parametrize('W', [1.0, 1.3, 1.6, 2.0, 2.37, 3.0, 5.5])
@pytest.mark.parametrize('o', [0.0, 0.1, 0.25, 0.3, 0.5])
def test_actual_overlap_at_least_requested(W, o):
    plan = compute_lanes(W, 0.5, o, 0.10)
    assert plan.shift <= plan.max_shift + 1e-9
    assert plan.actual_overlap >= o - 1e-9
    # First and last lanes always touch the clearance band on each side.
    assert plan.offsets[0] == approx(0.10 + 0.25)
    assert W - plan.offsets[-1] == approx(0.10 + 0.25)


# ---------- boustrophedon_waypoints ----------

def test_boustrophedon_alternates():
    pts = boustrophedon_waypoints((0.35, 0.8, 1.25), 0.5, 9.5)
    assert pts == [
        (0.5, 0.35, 0.0), (9.5, 0.35, 0.0),
        (9.5, 0.8, math.pi), (0.5, 0.8, math.pi),
        (0.5, 1.25, 0.0), (9.5, 1.25, 0.0),
    ]


def test_boustrophedon_reversed_direction():
    pts = boustrophedon_waypoints((0.35, 0.8), 9.5, 0.5)
    assert pts == [
        (9.5, 0.35, math.pi), (0.5, 0.35, math.pi),
        (0.5, 0.8, 0.0), (9.5, 0.8, 0.0),
    ]


def test_boustrophedon_zero_length_raises():
    with pytest.raises(ValueError):
        boustrophedon_waypoints((0.35,), 1.0, 1.0)


# ---------- corridor_to_world ----------

def test_corridor_to_world_yaw_zero():
    # Corridor along world +X, left wall at Y = 1.0; "from left wall" is world -Y.
    out = corridor_to_world([(2.0, 0.35, 0.0), (2.0, 0.35, math.pi)], 0.0, 1.0, 0.0)
    assert out[0] == approx((2.0, 0.65, 0.0))
    assert out[1][:2] == approx((2.0, 0.65))
    assert abs(out[1][2]) == approx(math.pi)


def test_corridor_to_world_yaw_half_pi():
    # Corridor along world +Y from (1, 2); right of travel is world +X.
    # X = 1 + 3*0 + 0.35*1 = 1.35, Y = 2 + 3*1 - 0.35*0 = 5.0.
    out = corridor_to_world([(3.0, 0.35, 0.0), (3.0, 0.35, math.pi)], 1.0, 2.0, math.pi / 2)
    assert out[0] == approx((1.35, 5.0, math.pi / 2))
    # pi/2 + pi = 3pi/2 wraps to -pi/2.
    assert out[1] == approx((1.35, 5.0, -math.pi / 2))


# ---------- coverage_stats ----------

def test_coverage_stats_basic():
    # 10 cells: 2 unseen, 6 seen once, 2 seen twice -> 80% covered, 2/8 = 25% overlap.
    assert coverage_stats([0, 0, 1, 1, 1, 1, 1, 1, 2, 3]) == approx((80.0, 25.0))


def test_coverage_stats_full_no_overlap():
    assert coverage_stats([1, 1, 1, 1]) == approx((100.0, 0.0))


def test_coverage_stats_empty_and_uncovered():
    assert coverage_stats([]) == (0.0, 0.0)
    assert coverage_stats([0, 0, 0]) == (0.0, 0.0)
    assert coverage_stats(iter([1, 2])) == approx((100.0, 50.0))
