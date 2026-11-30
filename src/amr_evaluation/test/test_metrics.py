"""Tests for the analysis maths on tiny synthetic CSVs with known answers (no ROS needed)."""

import csv
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from amr_evaluation import analyze_mission, analyze_odometry  # noqa: E402
from amr_evaluation.metrics import (count_episodes, interpolate_pose, mission_window,  # noqa: E402
                                    path_length, pose_errors, read_events, safety_stops,
                                    is_wait_state,
                                    to_float, waypoint_errors)

approx = pytest.approx


def write_csv(path, rows):
    cols = []
    for r in rows:
        cols += [c for c in r if c not in cols]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)


def write_events(path, events):
    """events: list of (t, source, dict or raw string)."""
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'source', 'json'])
        for t, src, data in events:
            w.writerow([t, src, data if isinstance(data, str) else json.dumps(data)])


def straight_run():
    """Ground truth drives 4 m along x in 4 s (t = 0..4).

    wheel: exact until the end, then 0.3 m sideways and 0.1 rad off -> final 0.3 m.
    ekf:   always 0.1 m ahead in x -> every error 0.1 m.
    """
    rows = []
    for i in range(5):
        rows.append({
            't': float(i), 'gt_x': 10.0 + i, 'gt_y': 5.0, 'gt_yaw': 0.0,
            'gt_odom_x': float(i), 'gt_odom_y': 0.0, 'gt_odom_yaw': 0.0,
            'wheel_x': float(i), 'wheel_y': 0.3 if i == 4 else 0.0,
            'wheel_yaw': 0.1 if i == 4 else 0.0,
            'ekf_x': i + 0.1, 'ekf_y': 0.0, 'ekf_yaw': 0.0,
            'amcl_x': '', 'amcl_y': '', 'amcl_yaw': '',
            'min_clearance': [0.5, 0.08, 0.5, 0.01, 0.5][i],
            'min_ultrasonic': [1.0, 0.4, 1.0, 0.2, 1.0][i],
        })
    return rows


# ---------------------------------------------------------------- small helpers

def test_to_float():
    assert to_float('1.5') == 1.5
    assert to_float('') is None and to_float(None) is None and to_float('abc') is None
    assert to_float('nan') is None
    assert to_float('inf') == math.inf


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 0)]) == approx(9.0)
    assert path_length([]) == 0.0 and path_length([(1, 1)]) == 0.0


# ---------------------------------------------------------------- odometry errors

def test_pose_errors_wheel():
    r = pose_errors(straight_run(), 'wheel', 'gt_odom')
    assert r['n'] == 5
    assert r['final_pos'] == approx(0.3)
    assert r['max_pos'] == approx(0.3)
    assert r['rms_pos'] == approx(math.sqrt(0.09 / 5))
    assert r['final_yaw'] == approx(0.1)
    assert r['path_length'] == approx(4.0)
    assert r['err_per_m'] == approx(0.3 / 4.0)


def test_pose_errors_ekf_constant_offset():
    r = pose_errors(straight_run(), 'ekf', 'gt_odom')
    assert r['final_pos'] == approx(0.1)
    assert r['rms_pos'] == approx(0.1)
    assert r['max_pos'] == approx(0.1)
    assert r['err_per_m'] == approx(0.025)
    assert r['final_yaw'] == approx(0.0)


def test_pose_errors_yaw_wraps():
    rows = [{'t': 0, 'e_x': 0, 'e_y': 0, 'e_yaw': 3.1, 'g_x': 0, 'g_y': 0, 'g_yaw': -3.1}]
    assert pose_errors(rows, 'e', 'g')['final_yaw'] == approx(2 * math.pi - 6.2)


def test_pose_errors_missing_data_is_none():
    r = pose_errors(straight_run(), 'amcl', 'gt')   # amcl cells are empty
    assert r['n'] == 0 and r['final_pos'] is None and r['err_per_m'] is None
    assert pose_errors([], 'wheel')['rms_pos'] is None


# ---------------------------------------------------------------- episodes and stops

def test_count_episodes_with_and_without_hysteresis():
    v = [0.2, 0.09, 0.095, 0.11, 0.09, 0.2, 0.05, 0.2]
    assert count_episodes(v, 0.10, 0.02) == 2   # 0.11 is not above 0.12: same episode
    assert count_episodes(v, 0.10, 0.0) == 3
    assert count_episodes([None, 0.05, None, 0.05], 0.10) == 1   # gaps don't end it
    assert count_episodes([math.inf, 0.5], 0.10) == 0


def test_safety_stops():
    events = [{'t': t, 'source': 'safety', 'data': {'state': s}, 'raw': ''}
              for t, s in [(0, 'IDLE'), (1, 'STOP_LIDAR_DROPOUT'), (2, 'STOP_FRONT'),
                           (4, 'OK'), (6, 'STOP_FRONT'), (7, 'OK')]]
    events.append({'t': 5, 'source': 'mission', 'data': {'state': 'STOP_X'}, 'raw': ''})
    n, by_state, total = safety_stops(events)
    assert n == 2
    assert by_state == {'STOP_LIDAR_DROPOUT': 1, 'STOP_FRONT': 2}
    assert total == approx(3.0 + 1.0)


def test_dynamic_waits_are_separate_from_stops():
    events = [{'t': t, 'source': 'safety', 'data': {'state': s}, 'raw': ''}
              for t, s in [(0, 'OK'), (1, 'WAIT_DYNAMIC'), (3, 'OK'), (4, 'WAIT_DYNAMIC'),
                           (5, 'STOP_FRONT'), (6, 'OK')]]
    n, _, total = safety_stops(events, in_episode=is_wait_state)
    assert n == 2 and total == approx(2.0 + 1.0)
    n, by_state, _ = safety_stops(events)
    assert n == 1 and by_state == {'STOP_FRONT': 1}


def test_safety_stops_in_a_window():
    events = [{'t': t, 'source': 'safety', 'data': {'state': s}, 'raw': ''}
              for t, s in [(1, 'STOP_LIDAR_DROPOUT'), (3, 'OK'),   # starts before the window
                           (5, 'STOP_FRONT'), (6, 'OK'), (8, 'STOP_REAR')]]   # last one open
    n, by_state, total = safety_stops(events, 2.0, 9.0)
    assert n == 2                                   # the stop at t=1 started outside
    assert by_state == {'STOP_FRONT': 1, 'STOP_REAR': 1}
    assert total == approx(1.0 + 1.0 + 1.0)         # 2-3 (clipped), 5-6, 8-9 (open to t1)


# ---------------------------------------------------------------- waypoints and missions

def test_interpolate_pose():
    rows = straight_run()
    assert interpolate_pose(rows, 2.5) == approx((12.5, 5.0, 0.0))
    assert interpolate_pose(rows, -3.0) == approx((10.0, 5.0, 0.0))   # clamp to first
    assert interpolate_pose(rows, 99.0) == approx((14.0, 5.0, 0.0))   # clamp to last
    assert interpolate_pose([], 1.0) is None


def test_interpolate_yaw_takes_the_short_way():
    rows = [{'t': 0, 'gt_x': 0, 'gt_y': 0, 'gt_yaw': 3.0},
            {'t': 1, 'gt_x': 0, 'gt_y': 0, 'gt_yaw': -3.0}]
    # halfway between 3.0 and -3.0 the short way is through pi, not through 0
    assert abs(interpolate_pose(rows, 0.5)[2]) == approx(math.pi)


def test_waypoint_errors():
    events = [
        {'t': 2.5, 'source': 'mission', 'raw': '',
         'data': {'event': 'waypoint_reached', 'name': 'A', 'goal': [12.5, 5.4, 0.2]}},
        {'t': 4.0, 'source': 'mission', 'raw': '',
         'data': {'event': 'goal_result', 'name': 'B', 'goal': [14.0, 5.0], 'outcome': 'failed'}},
        {'t': 1.0, 'source': 'mission', 'raw': '',   # no goal: not a waypoint event
         'data': {'event': 'waypoint_reached'}},
        {'t': 1.0, 'source': 'mission', 'raw': '',   # goal but no result: not a waypoint event
         'data': {'event': 'goal_sent', 'goal': [1, 2, 3]}},
    ]
    w = waypoint_errors(events, straight_run())
    assert [x['name'] for x in w] == ['A', 'B']
    assert w[0]['pos_err'] == approx(0.4)
    assert w[0]['yaw_err'] == approx(0.2)
    assert w[0]['outcome'] == 'waypoint_reached'
    assert w[1]['pos_err'] == approx(0.0)
    assert w[1]['yaw_err'] is None and w[1]['outcome'] == 'failed'


def test_mission_window():
    ev = [{'t': t, 'source': 'mission', 'data': d, 'raw': ''} for t, d in
          [(0.5, {'event': 'mission_done'}),        # before start: ignored
           (1.0, {'event': 'mission_start'}), (3.0, {'event': 'mission_start'}),
           (4.0, {'event': 'mission_done'}), (5.0, {'event': 'mission_done'})]]
    assert mission_window(ev) == (1.0, 4.0)
    assert mission_window([]) == (None, None)


# ---------------------------------------------------------------- whole scripts on files

def make_run(tmp_path):
    write_csv(tmp_path / 'trajectory.csv', straight_run())
    write_events(tmp_path / 'events.csv', [
        (0.2, 'safety', {'state': 'STOP_LIDAR_DROPOUT'}),   # start-up, before the mission
        (0.4, 'safety', {'state': 'IDLE'}),
        (1.0, 'mission', {'event': 'mission_start'}),
        (2.5, 'mission', {'event': 'waypoint_reached', 'name': 'A', 'goal': [12.5, 5.4, 0.0]}),
        (2.9, 'safety', {'state': 'STOP_FRONT'}),
        (3.2, 'safety', {'state': 'OK'}),
        (3.5, 'mission', 'this is not json, {'),
        (4.0, 'mission', {'event': 'mission_done'}),
    ])
    return tmp_path


def test_analyse_mission_end_to_end(tmp_path):
    m = analyze_mission.analyse(str(make_run(tmp_path)))
    assert m['mission_time'] == approx(3.0)
    assert m['near_misses'] == 2            # clearance 0.08 at t=1 and 0.01 at t=3
    assert m['collisions'] == 1             # 0.01 < 0.02
    assert m['min_clearance'] == approx(0.01)
    assert m['min_ultrasonic'] == approx(0.2)
    assert m['safety_stops'] == 1           # the start-up dropout is outside the window
    assert m['stopped_time'] == approx(0.3)
    assert m['path_length'] == approx(3.0)  # gt from t=1 to t=4
    assert m['waypoints'][0]['pos_err'] == approx(0.4)
    assert len(read_events(str(tmp_path / 'events.csv'))) == 8   # junk row kept, data None


def test_thresholds_from_run_info_and_cli(tmp_path):
    make_run(tmp_path)
    (tmp_path / 'run_info.json').write_text(json.dumps(
        {'params': {'near_miss_threshold': 0.05, 'collision_threshold': 0.005}}))
    m = analyze_mission.analyse(str(tmp_path))
    assert (m['near_misses'], m['collisions']) == (1, 0)
    m = analyze_mission.analyse(str(tmp_path), near_miss=0.2, collision=0.1)
    assert (m['near_misses'], m['collisions']) == (2, 2)   # 0.08 and 0.01 both < 0.1


def test_scripts_write_summaries(tmp_path, capsys):
    make_run(tmp_path)
    assert analyze_odometry.main([str(tmp_path), '--no-plot']) == 0
    assert analyze_mission.main([str(tmp_path), '--no-plot']) == 0
    odo = (tmp_path / 'odometry_summary.md').read_text()
    assert 'Wheel odometry' in odo and '0.300' in odo and '7.50 %' in odo
    assert 'AMCL' not in odo                # AMCL did not run
    mis = (tmp_path / 'mission_summary.md').read_text()
    assert '3.0 s' in mis and '| 1 | A |' in mis


def test_scripts_tolerate_an_empty_run(tmp_path):
    assert analyze_odometry.main([str(tmp_path), '--no-plot']) == 0
    assert analyze_mission.main([str(tmp_path), '--no-plot']) == 0
    assert 'n/a' in (tmp_path / 'odometry_summary.md').read_text()
    assert 'n/a' in (tmp_path / 'mission_summary.md').read_text()


def test_plots_are_written(tmp_path):
    pytest.importorskip('matplotlib')
    make_run(tmp_path)
    analyze_odometry.main([str(tmp_path)])
    analyze_mission.main([str(tmp_path)])
    assert (tmp_path / 'odometry.png').stat().st_size > 0
    assert (tmp_path / 'mission.png').stat().st_size > 0
