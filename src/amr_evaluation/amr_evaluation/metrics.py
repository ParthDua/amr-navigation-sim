"""The analysis maths (pure Python, no ROS, no numpy; unit-tested).

Input is what metrics_logger writes:
  trajectory.csv  one row per tick (10 Hz): poses, commands, clearance, safety state.
  events.csv      t, source, json: mission events and safety state changes.

Every function is tolerant: an empty cell, a missing column or a missing file gives None
("n/a" in the tables), never an exception.
"""

import csv
import json
import math
import os

from amr_evaluation.geometry import wrap_angle


# ----------------------------------------------------------------- reading

def to_float(value):
    """'1.5' -> 1.5; '', None, 'nan' or junk -> None. 'inf' stays inf (it means 'nothing near')."""
    if value is None:
        return None
    try:
        x = float(value)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(x) else x


def read_csv(path):
    """All rows of a CSV as dicts (column -> text). Missing file -> []."""
    if not os.path.isfile(path):
        return []
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def read_events(path):
    """events.csv -> list of {'t': float, 'source': str, 'data': dict or None, 'raw': str}."""
    events = []
    for row in read_csv(path):
        raw = row.get('json') or ''
        try:
            data = json.loads(raw)
        except (TypeError, ValueError):
            data = None
        if not isinstance(data, dict):
            data = None
        events.append({'t': to_float(row.get('t')), 'source': row.get('source') or '',
                       'data': data, 'raw': raw})
    return events


def column(rows, name):
    """One column as floats (None where empty or missing)."""
    return [to_float(r.get(name)) for r in rows]


def fmt(x, digits=3, unit=''):
    """Number for a table: None -> 'n/a'."""
    if x is None:
        return 'n/a'
    if isinstance(x, float) and math.isinf(x):
        return 'inf'
    if isinstance(x, int):
        return f'{x}{unit}'
    return f'{x:.{digits}f}{unit}'


# ----------------------------------------------------------------- odometry

def path_length(points):
    """Sum of straight-line steps between consecutive (x, y) points."""
    total = 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def pose_errors(rows, est='wheel', ref='gt_odom'):
    """Compare an estimate (columns est_x, est_y, est_yaw) with a reference (ref_x, ...).

    Uses only rows where both positions exist. Returns a dict:
      n              number of rows compared
      final_pos      |position error| in the last compared row           (m)
      final_yaw      |wrap(est_yaw - ref_yaw)| in the last compared row  (rad)
      rms_pos        sqrt(mean(error^2)) over all compared rows          (m)
      max_pos        largest position error                              (m)
      rms_yaw        sqrt(mean(yaw error^2))                             (rad)
      path_length    reference path length over the compared rows        (m)
      err_per_m      final_pos / path_length (0.05 = 5 cm per metre driven)
      t, err         time and position-error series (for the plot)
    All values are None when there is nothing to compare.
    """
    t_col, pairs = [], []
    for r in rows:
        ex, ey = to_float(r.get(est + '_x')), to_float(r.get(est + '_y'))
        rx, ry = to_float(r.get(ref + '_x')), to_float(r.get(ref + '_y'))
        if None in (ex, ey, rx, ry):
            continue
        eyaw, ryaw = to_float(r.get(est + '_yaw')), to_float(r.get(ref + '_yaw'))
        t_col.append(to_float(r.get('t')))
        pairs.append((ex, ey, eyaw, rx, ry, ryaw))

    out = {'n': len(pairs), 'final_pos': None, 'final_yaw': None, 'rms_pos': None,
           'max_pos': None, 'rms_yaw': None, 'path_length': None, 'err_per_m': None,
           't': t_col, 'err': []}
    if not pairs:
        return out

    errs = [math.hypot(ex - rx, ey - ry) for ex, ey, _, rx, ry, _ in pairs]
    yaw_errs = [wrap_angle(eyaw - ryaw) for _, _, eyaw, _, _, ryaw in pairs
                if eyaw is not None and ryaw is not None]
    ex, ey, eyaw, rx, ry, ryaw = pairs[-1]
    length = path_length([(p[3], p[4]) for p in pairs])

    out.update({
        'final_pos': errs[-1],
        'final_yaw': (abs(wrap_angle(eyaw - ryaw))
                      if eyaw is not None and ryaw is not None else None),
        'rms_pos': math.sqrt(sum(e * e for e in errs) / len(errs)),
        'max_pos': max(errs),
        'rms_yaw': (math.sqrt(sum(e * e for e in yaw_errs) / len(yaw_errs))
                    if yaw_errs else None),
        'path_length': length,
        'err_per_m': errs[-1] / length if length > 0.0 else None,
        'err': errs,
    })
    return out


# ----------------------------------------------------------------- episodes

def count_episodes(values, threshold, hysteresis=0.0):
    """How many separate times does `values` drop below `threshold`?

    An episode starts when a value goes below `threshold` and ends only when a value is
    back above `threshold + hysteresis`. The hysteresis stops sensor noise around the
    threshold (0.099, 0.101, 0.099 ...) from counting as many episodes.
    None values (no data) are skipped: they neither start nor end an episode.
    """
    count, inside = 0, False
    for v in values:
        if v is None:
            continue
        if not inside and v < threshold:
            count += 1
            inside = True
        elif inside and v > threshold + hysteresis:
            inside = False
    return count


def is_stop_state(state):
    return isinstance(state, str) and state.startswith('STOP')


def is_wait_state(state):
    """WAIT_DYNAMIC (hold) and WAIT_BACKOFF (reversing out of a moving obstacle's way)."""
    return isinstance(state, str) and state.startswith('WAIT_')


def overlap(a0, a1, t0, t1):
    """Length of the part of [a0, a1] inside the window [t0, t1] (None = no limit)."""
    lo = a0 if t0 is None else max(a0, t0)
    hi = a1 if t1 is None else min(a1, t1)
    return max(0.0, hi - lo)


def safety_stops(events, t0=None, t1=None, in_episode=is_stop_state):
    """Safety stop episodes from the 'safety' events (one event per state change).

    `in_episode(state)` says which states belong to an episode: by default every STOP_* state;
    `is_wait_state` counts the WAIT_DYNAMIC waits for a moving obstacle instead.

    An episode starts when the state changes from a non-STOP state into a STOP_* state;
    STOP_FRONT -> STOP_NO_SENSOR_DATA is still the same episode. Only episodes that START
    inside the window [t0, t1] are counted; time stopped is clipped to the window. A stop
    still active at the end lasts until t1 (or the last safety event if t1 is None).
    Returns (number of episodes, {stop state: times entered}, seconds spent stopped).
    """
    count, by_state, total, inside, t_enter, last_t = 0, {}, 0.0, False, None, None

    def in_window(t):
        return t is not None and (t0 is None or t >= t0) and (t1 is None or t <= t1)

    for e in events:
        if e['source'] != 'safety' or e['data'] is None or e['t'] is None:
            continue
        state, t = e['data'].get('state'), e['t']
        last_t = t
        if in_episode(state):
            if in_window(t):
                by_state[state] = by_state.get(state, 0) + 1
            if not inside:
                inside, t_enter = True, t
                if in_window(t):
                    count += 1
        elif inside:
            inside = False
            total += overlap(t_enter, t, t0, t1)
    if inside:
        end = t1 if t1 is not None else last_t
        total += overlap(t_enter, end, t0, t1)
    return count, by_state, total


# ----------------------------------------------------------------- missions

def mission_window(events):
    """(t_start, t_done): first 'mission_start', then the first 'mission_done' after it."""
    t_start = t_done = None
    for e in events:
        name = (e['data'] or {}).get('event')
        if name == 'mission_start' and t_start is None:
            t_start = e['t']
        elif name == 'mission_done' and t_start is not None and t_done is None:
            t_done = e['t']
    return t_start, t_done


def is_waypoint_event(data):
    """A mission event that says how a goal ended: it has a 'goal' and a result."""
    if not isinstance(data, dict):
        return False
    goal = data.get('goal')
    if not isinstance(goal, (list, tuple)) or len(goal) < 2:
        return False
    return ('reached' in data or 'outcome' in data
            or 'reached' in str(data.get('event', '')))


def interpolate_pose(rows, t, prefix='gt'):
    """(x, y, yaw) at time t, linearly interpolated between the two neighbouring rows.

    Before the first / after the last row: the nearest row. Yaw is interpolated along the
    short way round (via wrap_angle). None if there is no data.
    """
    samples = []
    for r in rows:
        rt = to_float(r.get('t'))
        x, y = to_float(r.get(prefix + '_x')), to_float(r.get(prefix + '_y'))
        if None in (rt, x, y):
            continue
        samples.append((rt, x, y, to_float(r.get(prefix + '_yaw'))))
    if not samples or t is None:
        return None
    samples.sort(key=lambda s: s[0])
    if t <= samples[0][0]:
        return samples[0][1:]
    if t >= samples[-1][0]:
        return samples[-1][1:]
    for (t0, x0, y0, a0), (t1, x1, y1, a1) in zip(samples, samples[1:]):
        if t0 <= t <= t1:
            f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            yaw = None
            if a0 is not None and a1 is not None:
                yaw = wrap_angle(a0 + f * wrap_angle(a1 - a0))
            return x0 + f * (x1 - x0), y0 + f * (y1 - y0), yaw
    return None


def waypoint_errors(events, rows, prefix='gt'):
    """For each waypoint event: where was the robot really (ground truth), vs the goal?

    Goals are in the map frame, which is the world frame in this project, so they are
    compared with gt_x, gt_y, gt_yaw. Returns a list of dicts:
      name, outcome, t, goal (list), pos_err (m), yaw_err (rad, absolute, or None).
    """
    out = []
    for e in events:
        d = e['data']
        if not is_waypoint_event(d):
            continue
        goal = [to_float(g) for g in d['goal']]
        outcome = d.get('outcome', d.get('reached', d.get('event')))
        pose = interpolate_pose(rows, e['t'], prefix)
        pos_err = yaw_err = None
        if pose is not None and goal[0] is not None and goal[1] is not None:
            pos_err = math.hypot(pose[0] - goal[0], pose[1] - goal[1])
            if len(goal) >= 3 and goal[2] is not None and pose[2] is not None:
                yaw_err = abs(wrap_angle(pose[2] - goal[2]))
        out.append({'name': d.get('name', ''), 'outcome': outcome, 't': e['t'],
                    'goal': goal, 'pos_err': pos_err, 'yaw_err': yaw_err})
    return out


def rows_between(rows, t0, t1):
    """Rows with t0 <= t <= t1 (None means no limit on that side)."""
    out = []
    for r in rows:
        t = to_float(r.get('t'))
        if t is None:
            continue
        if (t0 is None or t >= t0) and (t1 is None or t <= t1):
            out.append(r)
    return out


def finite_min(values):
    """Smallest value, ignoring None. None if there are none."""
    vals = [v for v in values if v is not None]
    return min(vals) if vals else None


def xy_series(rows, prefix):
    """(xs, ys) of the rows where both prefix_x and prefix_y exist (for plots)."""
    xs, ys = [], []
    for r in rows:
        x, y = to_float(r.get(prefix + '_x')), to_float(r.get(prefix + '_y'))
        if x is not None and y is not None:
            xs.append(x)
            ys.append(y)
    return xs, ys
