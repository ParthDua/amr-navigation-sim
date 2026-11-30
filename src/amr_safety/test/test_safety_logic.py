"""Unit tests for amr_safety.safety_logic (no ROS needed).

Run from the workspace root:  python3 -m pytest src/amr_safety/test -q
"""

import math
import os
import sys

import pytest

# Make `import amr_safety` work without colcon build / install.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from amr_safety import safety_logic as sl  # noqa: E402
from amr_safety.safety_logic import SafetyParams, decide  # noqa: E402

P = SafetyParams()   # 0.25 stop, 0.50 slow, 0.5 s timeouts
FAR = 4.0            # ultrasonic max range: nothing detected
FRESH = 0.05         # a reading 50 ms old


def run(vx, wz, front=FAR, rear=FAR, cmd_age=FRESH, scan_age=FRESH,
        front_age=FRESH, rear_age=FRESH, params=P):
    """decide() with everything healthy unless a test overrides it."""
    return decide(vx, wz, cmd_age, front, rear, scan_age, front_age, rear_age, params)


# ---------- OK ----------

def test_clear_path_passes_command_through():
    d = run(0.4, 0.3)
    assert d == (0.4, 0.3, sl.OK, 'clear')


def test_decision_unpacks_like_a_tuple():
    vx, wz, state, reason = run(0.2, 0.0)
    assert (vx, wz, state) == (0.2, 0.0, sl.OK)


def test_pure_rotation_allowed_even_with_obstacles_both_sides():
    d = run(0.0, 1.0, front=0.05, rear=0.05)
    assert (d.vx, d.wz, d.state) == (0.0, 1.0, sl.OK)


def test_pure_rotation_allowed_with_stale_ultrasonics():
    d = run(0.0, 1.0, front_age=None, rear_age=None)
    assert d.state == sl.OK and d.wz == 1.0


# ---------- directional blocking ----------

def test_front_obstacle_blocks_forward_but_keeps_rotation():
    d = run(0.4, 0.5, front=0.20)
    assert (d.vx, d.wz, d.state) == (0.0, 0.5, sl.STOP_FRONT)


def test_front_obstacle_still_allows_reversing():
    d = run(-0.3, 0.0, front=0.10)
    assert (d.vx, d.state) == (-0.3, sl.OK)


def test_rear_obstacle_blocks_backward_but_keeps_rotation():
    d = run(-0.3, -0.4, rear=0.10)
    assert (d.vx, d.wz, d.state) == (0.0, -0.4, sl.STOP_REAR)


def test_rear_obstacle_still_allows_forward():
    d = run(0.3, 0.0, rear=0.05)
    assert (d.vx, d.state) == (0.3, sl.OK)


def test_exactly_at_stop_distance_is_slow_not_stop():
    # Rule is "closer than stop_distance"; at exactly 0.25 the slow scale is already 0.
    d = run(0.4, 0.0, front=0.25)
    assert d.state == sl.SLOW and d.vx == 0.0


def test_zero_gap_is_stop():
    assert run(0.1, 0.0, front=0.0).state == sl.STOP_FRONT


# ---------- slow zone ----------

def test_slow_zone_halfway_halves_speed():
    d = run(0.4, 0.2, front=0.375)
    assert d.state == sl.SLOW
    assert d.vx == pytest.approx(0.2)
    assert d.wz == 0.2              # turning is not scaled


def test_slow_zone_applies_when_reversing_towards_rear_obstacle():
    d = run(-0.4, 0.0, rear=0.30)   # 0.05 into a 0.25 band -> x0.2
    assert d.state == sl.SLOW
    assert d.vx == pytest.approx(-0.08)


def test_at_slow_distance_is_ok():
    d = run(0.4, 0.0, front=0.50)
    assert (d.vx, d.state) == (0.4, sl.OK)


@pytest.mark.parametrize('gap, expected', [
    (0.10, 0.0), (0.25, 0.0), (0.30, 0.2), (0.375, 0.5), (0.45, 0.8),
    (0.50, 1.0), (4.0, 1.0), (math.inf, 1.0),
])
def test_slow_scale_is_linear_between_stop_and_slow(gap, expected):
    assert sl.slow_scale(gap, P) == pytest.approx(expected)


def test_infinite_gap_means_clear():
    assert run(0.4, 0.0, front=math.inf).state == sl.OK


# ---------- LiDAR dropout ----------

def test_lidar_never_received_is_full_stop():
    d = run(0.4, 0.5, scan_age=None)
    assert (d.vx, d.wz, d.state) == (0.0, 0.0, sl.STOP_LIDAR_DROPOUT)
    assert 'no /scan' in d.reason


def test_lidar_too_old_is_full_stop_even_for_rotation():
    d = run(0.0, 1.0, scan_age=0.8)
    assert (d.vx, d.wz, d.state) == (0.0, 0.0, sl.STOP_LIDAR_DROPOUT)
    assert '0.80' in d.reason


def test_lidar_just_inside_timeout_is_ok():
    assert run(0.4, 0.0, scan_age=0.5).state == sl.OK


def test_lidar_dropout_outranks_idle():
    d = run(0.0, 0.0, cmd_age=None, scan_age=None)
    assert d.state == sl.STOP_LIDAR_DROPOUT


# ---------- stale ultrasonics ----------

def test_stale_front_ultrasonic_blocks_forward_only():
    d = run(0.4, 0.3, front_age=0.9)
    assert (d.vx, d.wz, d.state) == (0.0, 0.3, sl.STOP_NO_SENSOR_DATA)
    assert 'front' in d.reason
    assert run(-0.2, 0.0, front_age=0.9).state == sl.OK   # reversing still fine


def test_missing_rear_ultrasonic_blocks_backward_only():
    d = run(-0.2, 0.0, rear_age=None)
    assert (d.vx, d.state) == (0.0, sl.STOP_NO_SENSOR_DATA)
    assert 'rear' in d.reason
    assert run(0.2, 0.0, rear_age=None).state == sl.OK


def test_stale_beats_a_far_reading():
    # A stale "4 m, all clear" must not be trusted.
    assert run(0.4, 0.0, front=FAR, front_age=2.0).state == sl.STOP_NO_SENSOR_DATA


# ---------- command timeout ----------

def test_no_command_ever_outputs_zero():
    d = run(0.4, 0.4, cmd_age=None)
    assert (d.vx, d.wz, d.state) == (0.0, 0.0, sl.IDLE)


def test_old_command_outputs_zero():
    assert run(0.4, 0.4, cmd_age=0.6) == (0.0, 0.0, sl.IDLE, 'no fresh /cmd_vel')


def test_nan_command_outputs_zero():
    d = run(math.nan, 0.0)
    assert (d.vx, d.wz, d.state) == (0.0, 0.0, sl.IDLE)


# ---------- clock jumps ----------

def test_negative_age_from_clock_reset_is_stale():
    assert sl.is_stale(-0.1, 0.5)
    assert run(0.4, 0.0, scan_age=-1.0).state == sl.STOP_LIDAR_DROPOUT


@pytest.mark.parametrize('age, stale', [
    (None, True), (math.inf, True), (math.nan, True), (-0.01, True),
    (0.0, False), (0.5, False), (0.5001, True),
])
def test_is_stale(age, stale):
    assert sl.is_stale(age, 0.5) is stale


# ---------- helpers ----------

def test_every_state_is_reachable():
    seen = {
        run(0.4, 0.0).state,
        run(0.4, 0.0, front=0.4).state,
        run(0.4, 0.0, cmd_age=None).state,
        run(0.4, 0.0, front=0.1).state,
        run(-0.4, 0.0, rear=0.1).state,
        run(0.4, 0.0, scan_age=None).state,
        run(0.4, 0.0, front_age=None).state,
        decide(0.4, 0.0, FRESH, FAR, FAR, FRESH, FRESH, FRESH, P, dynamic_hold=True).state,
        decide(0.4, 0.0, FRESH, FAR, FAR, FRESH, FRESH, FRESH, P,
               dynamic_backoff=True).state,
    }
    assert seen == set(sl.ALL_STATES)


def test_is_stop_state():
    assert sl.is_stop_state(sl.STOP_FRONT)
    assert sl.is_stop_state(sl.STOP_LIDAR_DROPOUT)
    assert not sl.is_stop_state(sl.SLOW)
    assert not sl.is_stop_state(sl.IDLE)
    assert not sl.is_stop_state(sl.OK)


@pytest.mark.parametrize('value, gap', [
    (1.2, 1.2), (4.0, 4.0), (math.inf, math.inf), (-math.inf, 0.0), (math.nan, None),
])
def test_range_reading_to_gap_follows_rep117(value, gap):
    assert sl.range_reading_to_gap(value) == gap


@pytest.mark.parametrize('kwargs', [
    dict(stop_distance=0.0),
    dict(stop_distance=0.5, slow_distance=0.5),
    dict(stop_distance=0.5, slow_distance=0.3),
    dict(scan_timeout=0.0),
    dict(range_timeout=-1.0),
    dict(cmd_timeout=0.0),
])
def test_bad_params_rejected(kwargs):
    with pytest.raises(ValueError):
        SafetyParams(**kwargs).validate()


def test_default_params_valid():
    SafetyParams().validate()


def test_custom_params_used():
    p = SafetyParams(stop_distance=0.5, slow_distance=1.0)
    assert run(0.4, 0.0, front=0.4, params=p).state == sl.STOP_FRONT
    assert run(0.4, 0.0, front=0.75, params=p).vx == pytest.approx(0.2)


def test_stop_hysteresis_holds_until_release_distance():
    p = SafetyParams(release_margin=0.05)
    args = dict(cmd_age=0.0, rear_min=float('inf'), scan_age=0.0, front_age=0.0,
                rear_age=0.0, params=p)
    # 0.26 m: just outside stop. Without memory -> SLOW; after a STOP_FRONT -> still stopped.
    assert decide(0.3, 0.1, front_min=0.26, **args).state == 'SLOW'
    d = decide(0.3, 0.1, front_min=0.26, prev_state='STOP_FRONT', **args)
    assert (d.vx, d.wz, d.state) == (0.0, 0.1, 'STOP_FRONT')
    # Released at stop + margin = 0.30 m.
    assert decide(0.3, 0.1, front_min=0.31, prev_state='STOP_FRONT', **args).state == 'SLOW'
    # Hysteresis is per side: a front stop does not hold a reverse command.
    assert decide(-0.1, 0.0, front_min=0.26, prev_state='STOP_FRONT', **args).state == 'OK'


def test_negative_release_margin_rejected():
    with pytest.raises(ValueError):
        SafetyParams(release_margin=-0.01).validate()


def test_dynamic_hold_blocks_forward_only_and_keeps_turning():
    p = SafetyParams()
    args = dict(cmd_age=0.0, front_min=float('inf'), rear_min=float('inf'), scan_age=0.0,
                front_age=0.0, rear_age=0.0, params=p, dynamic_hold=True)
    d = decide(0.3, 0.4, **args)
    assert (d.vx, d.wz, d.state) == (0.0, 0.4, 'WAIT_DYNAMIC')
    assert decide(-0.1, 0.0, **args).state == 'OK'          # reversing is still allowed
    assert decide(0.0, 0.5, **args).state == 'OK'           # turning in place too
    # A real front stop keeps its own (more important) state.
    assert decide(0.3, 0.0, **{**args, 'front_min': 0.1}).state == 'STOP_FRONT'
    assert decide(0.3, 0.0, **{**args, 'dynamic_hold': False}).state == 'OK'


def test_wait_dynamic_is_not_a_stop_state():
    assert not sl.is_stop_state('WAIT_DYNAMIC')


def test_dynamic_backoff_reverses_and_respects_the_rear_sensors():
    p = SafetyParams(backoff_speed=0.15)
    args = dict(cmd_age=0.0, front_min=float('inf'), rear_min=float('inf'), scan_age=0.0,
                front_age=0.0, rear_age=0.0, params=p, dynamic_hold=True, dynamic_backoff=True)
    d = decide(0.3, 0.4, **args)                       # Nav2 wants forward + turn
    assert (d.vx, d.wz, d.state) == (-0.15, 0.0, 'WAIT_BACKOFF')
    assert decide(0.0, 0.5, **args).state == 'WAIT_BACKOFF'     # turning swings the nose too
    assert decide(0.3, 0.0, **{**args, 'rear_min': 0.1}).state == 'STOP_REAR'
    slow = decide(0.3, 0.0, **{**args, 'rear_min': 0.4})
    assert slow.state == 'WAIT_BACKOFF' and -0.15 < slow.vx < 0.0
    assert decide(-0.2, 0.0, **args).state == 'OK'     # Nav2 already reversing: pass through
    assert decide(0.3, 0.0, **{**args, 'cmd_age': None}).state == 'IDLE'   # nobody driving


def test_negative_backoff_speed_rejected():
    with pytest.raises(ValueError):
        SafetyParams(backoff_speed=-0.1).validate()
