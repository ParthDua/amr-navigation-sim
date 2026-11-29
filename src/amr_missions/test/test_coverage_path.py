import math

import pytest

from amr_missions.coverage_path import transition_steps, wrap

# Corridor along +x, walls at y = +1 and y = -1, centre line y = 0 (like coverage.sdf).
MID = (4.0, 0.0)


def end_pose(steps, xy, yaw):
    """Apply the steps to a pose: spin = set yaw, forward/backup = drive along the heading."""
    x, y = xy
    for kind, v in steps:
        if kind == 'spin':
            yaw = v
        else:
            sign = 1.0 if kind == 'forward' else -1.0
            x += sign * v * math.cos(yaw)
            y += sign * v * math.sin(yaw)
    return x, y, yaw


def faces_middle(steps, xy):
    yaw = steps[0][1]
    return math.sin(yaw) * (MID[1] - xy[1]) > 0      # heading points towards y = 0


def test_from_centre_to_outer_left_lane_backs_up():
    # Robot on the centre line heading +x; lane at y = +0.6 (towards the left wall).
    steps = transition_steps((1.0, 0.0), (1.0, 0.6), 0.0, MID)
    assert [k for k, _ in steps] == ['spin', 'backup', 'spin']
    assert steps[0][1] == pytest.approx(-math.pi / 2)    # faces away from the lane (-y)
    assert end_pose(steps, (1.0, 0.0), 0.0) == (pytest.approx(1.0), pytest.approx(0.6),
                                                pytest.approx(0.0))


def test_from_outer_lane_inwards_drives_forward_facing_the_middle():
    # End of the outer left lane (y = 0.6, heading +x); next lane y = 0.2 heading -x.
    steps = transition_steps((6.8, 0.6), (6.8, 0.2), math.pi, MID)
    assert [k for k, _ in steps] == ['spin', 'forward', 'spin']
    assert faces_middle(steps, (6.8, 0.6))              # never faces the nearby wall
    x, y, yaw = end_pose(steps, (6.8, 0.6), 0.0)
    assert (x, y) == (pytest.approx(6.8), pytest.approx(0.2))
    assert abs(wrap(yaw - math.pi)) < 1e-9


def test_inner_to_outer_right_lane_backs_up_facing_the_middle():
    # From y = -0.2 out to the right outer lane y = -0.6: towards the wall -> back up.
    steps = transition_steps((6.8, -0.2), (6.8, -0.6), math.pi, MID)
    assert [k for k, _ in steps] == ['spin', 'backup', 'spin']
    assert faces_middle(steps, (6.8, -0.2))
    assert end_pose(steps, (6.8, -0.2), 0.0)[1] == pytest.approx(-0.6)


def test_shortfall_moves_less():
    steps = transition_steps((1.0, 0.0), (1.0, -0.65), 0.0, MID, shortfall=0.03)
    assert steps[1] == ('backup', pytest.approx(0.62))
    assert end_pose(steps, (1.0, 0.0), 0.0)[1] == pytest.approx(-0.62)


def test_along_lane_offset_is_ignored():
    steps = transition_steps((1.1, 0.0), (1.0, 0.4), 0.0, MID)
    assert steps[1][1] == pytest.approx(0.4)


def test_tiny_shift_only_turns():
    assert transition_steps((1.0, 0.0), (1.0, 0.02), math.pi, MID) == \
        [('spin', pytest.approx(math.pi))]


def test_robot_just_off_centre_still_backs_into_outer_lane():
    # task_c_run5: robot 1 mm left of the measured middle, lane at y = +0.6. It must face the
    # middle side of the target lane (-y) and reverse, not face the wall and drive forward.
    steps = transition_steps((1.0, 0.001), (1.0, 0.6), 0.0, MID)
    assert [k for k, _ in steps] == ['spin', 'backup', 'spin']
    assert steps[0][1] == pytest.approx(-math.pi / 2)
    assert end_pose(steps, (1.0, 0.001), 0.0)[1] == pytest.approx(0.6)


def test_target_on_centre_line_uses_robot_side():
    # Odd lane count: the middle lane is on the centre line. From y = 0.4 face -y, drive forward.
    steps = transition_steps((1.0, 0.4), (1.0, 0.0), math.pi, MID)
    assert [k for k, _ in steps] == ['spin', 'forward', 'spin']
    assert end_pose(steps, (1.0, 0.4), 0.0)[1] == pytest.approx(0.0)
