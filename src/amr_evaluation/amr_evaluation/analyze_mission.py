"""Mission metrics: waypoint errors, mission time, near-misses, collisions, safety stops.

    python3 -m amr_evaluation.analyze_mission results/<run_name>
    ros2 run amr_evaluation analyze_mission results/<run_name> [--near-miss 0.10]

Reads <run_dir>/events.csv and trajectory.csv, prints the summary, writes
mission_summary.md and mission.png (if matplotlib exists) into the run directory.

Analysis window: from the first 'mission_start' event to the first 'mission_done' after it.
Without 'mission_start' the whole recording is used; without 'mission_done' it runs to the
end of the recording. Counting only inside the window matters: at start-up the safety gate
reports STOP_LIDAR_DROPOUT until the first scan arrives, which is not a mission event.
"""

import argparse
import json
import math
import os
import sys

from amr_evaluation.metrics import (column, count_episodes, finite_min, fmt, mission_window,
                                    path_length, read_csv, read_events, rows_between,
                                    safety_stops, to_float, is_wait_state, waypoint_errors, xy_series)
from amr_evaluation.plotting import get_pyplot

DEFAULTS = {'near_miss_threshold': 0.10, 'collision_threshold': 0.02}


def thresholds(run_dir, near_miss, collision):
    """Command-line value, else the value the logger ran with (run_info.json), else default."""
    info = {}
    path = os.path.join(run_dir, 'run_info.json')
    if os.path.isfile(path):
        try:
            with open(path) as f:
                info = json.load(f).get('params', {})
        except (OSError, ValueError):
            info = {}
    nm = near_miss if near_miss is not None else to_float(info.get('near_miss_threshold'))
    col = collision if collision is not None else to_float(info.get('collision_threshold'))
    return (DEFAULTS['near_miss_threshold'] if nm is None else nm,
            DEFAULTS['collision_threshold'] if col is None else col)


def analyse(run_dir, near_miss=None, collision=None, hysteresis=0.02):
    """All mission numbers as a dict (also used by the tests)."""
    rows = read_csv(os.path.join(run_dir, 'trajectory.csv'))
    events = read_events(os.path.join(run_dir, 'events.csv'))
    nm_thr, col_thr = thresholds(run_dir, near_miss, collision)

    t_start, t_done = mission_window(events)
    win_rows = rows_between(rows, t_start, t_done)
    # Window end for an open safety stop: mission_done, else the last trajectory row.
    t_end = t_done
    if t_end is None:
        times = [t for t in column(rows, 't') if t is not None]
        t_end = max(times) if times else None

    clearance = column(win_rows, 'min_clearance')
    stops, stops_by_state, stopped_time = safety_stops(events, t_start, t_end)
    waits, _, wait_time = safety_stops(events, t_start, t_end, in_episode=is_wait_state)
    xs, ys = xy_series(win_rows, 'gt')

    return {
        'rows': rows, 'events': events, 'win_rows': win_rows,
        't_start': t_start, 't_done': t_done,
        'mission_time': (t_done - t_start) if None not in (t_start, t_done) else None,
        'waypoints': waypoint_errors(events, rows),
        'near_miss_threshold': nm_thr, 'collision_threshold': col_thr,
        'hysteresis': hysteresis,
        'near_misses': count_episodes(clearance, nm_thr, hysteresis),
        'collisions': count_episodes(clearance, col_thr, hysteresis),
        'min_clearance': finite_min(clearance),
        'min_ultrasonic': finite_min(column(win_rows, 'min_ultrasonic')),
        'safety_stops': stops, 'safety_stops_by_state': stops_by_state,
        'stopped_time': stopped_time,
        'dynamic_waits': waits, 'dynamic_wait_time': wait_time,
        'path_length': path_length(list(zip(xs, ys))) if xs else None,
    }


def report(name, m):
    if m['t_start'] is None:
        win = 'whole recording (no mission_start event)'
    elif m['t_done'] is None:
        win = f"{fmt(m['t_start'], 1)} s to end of recording (no mission_done)"
    else:
        win = f"{fmt(m['t_start'], 1)} s to {fmt(m['t_done'], 1)} s"
    lines = [f'# Mission summary: {name}', '',
             f'Analysis window: {win}', '',
             '| Metric | Value |', '|---|---|',
             f"| Mission time (mission_start -> mission_done) "
             f"| {fmt(m['mission_time'], 1, ' s')} |",
             f"| Ground-truth path length | {fmt(m['path_length'], 2, ' m')} |",
             f"| Closest approach (LiDAR points to footprint) "
             f"| {fmt(m['min_clearance'], 3, ' m')} |",
             f"| Near-miss episodes (< {m['near_miss_threshold']:.2f} m) | {m['near_misses']} |",
             f"| Collision episodes (< {m['collision_threshold']:.2f} m) | {m['collisions']} |",
             f"| Min ultrasonic range | {fmt(m['min_ultrasonic'], 3, ' m')} |",
             f"| Safety stop episodes | {m['safety_stops']} |",
             f"| Time in safety stop | {fmt(m['stopped_time'], 1, ' s')} |",
             f"| Waits for a moving obstacle (WAIT_DYNAMIC or WAIT_BACKOFF) | {m['dynamic_waits']} |",
             f"| Time waiting for a moving obstacle | {fmt(m['dynamic_wait_time'], 1, ' s')} |",
             '']
    if m['safety_stops_by_state']:
        parts = ', '.join(f'{k}: {v}' for k, v in sorted(m['safety_stops_by_state'].items()))
        lines += [f'Safety stop states entered: {parts}', '']

    lines += ['## Waypoints (ground truth at the event time vs goal, map = world frame)', '']
    if not m['waypoints']:
        lines += ['No waypoint events (events with a goal and a reached/outcome field).', '']
    else:
        lines += ['| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) '
                  '| Heading error (deg) |', '|---|---|---|---|---|---|---|']
        for i, w in enumerate(m['waypoints'], 1):
            goal = ', '.join(fmt(g, 2) for g in w['goal'])
            yaw = None if w['yaw_err'] is None else math.degrees(w['yaw_err'])
            lines.append(f"| {i} | {w['name']} | {w['outcome']} | {fmt(w['t'], 1)} | ({goal}) "
                         f"| {fmt(w['pos_err'])} | {fmt(yaw, 1)} |")
        # Only reached waypoints: a skipped goal's "error" is just where the robot gave up.
        reached = [w for w in m['waypoints'] if w['outcome'] in ('reached', 'succeeded')]
        errs = [w['pos_err'] for w in reached if w['pos_err'] is not None]
        yerrs = [abs(math.degrees(w['yaw_err'])) for w in reached if w['yaw_err'] is not None]
        if errs:
            lines += ['', f'Reached waypoints: mean position error {fmt(sum(errs) / len(errs))} m, '
                          f'max {fmt(max(errs))} m over {len(errs)} waypoints'
                          + (f'; mean heading error {fmt(sum(yerrs) / len(yerrs), 1)} deg.'
                             if yerrs else '.')]
        others = [f"{w['name']} ({w['outcome']})" for w in m['waypoints'] if w not in reached]
        if others:
            lines.append(f"Not reached (excluded from the mean): {', '.join(others)}.")
        lines.append('')
    lines += [f"Episodes use a hysteresis of {m['hysteresis']:.2f} m: an episode ends only "
              'when the clearance is back above threshold + hysteresis. A collision episode '
              'is also counted as a near-miss episode.', '']
    return '\n'.join(lines)


def plot(m, path):
    plt = get_pyplot()
    if plt is None:
        return False
    fig, ax = plt.subplots(figsize=(8, 7))
    xs, ys = xy_series(m['rows'], 'gt')
    if xs:
        ax.plot(xs, ys, 'k-', linewidth=1.0, label='ground truth (whole recording)')
    ax_, ay_ = xy_series(m['rows'], 'amcl')
    if ax_:
        ax.plot(ax_, ay_, 'b--', linewidth=0.8, label='AMCL estimate')
    near = []
    for r in m['win_rows']:
        c = to_float(r.get('min_clearance'))
        p = (to_float(r.get('gt_x')), to_float(r.get('gt_y')))
        if c is not None and c < m['near_miss_threshold'] and None not in p:
            near.append(p)
    if near:
        ax.plot([p[0] for p in near], [p[1] for p in near], 'r.', markersize=4,
                label=f"clearance < {m['near_miss_threshold']:.2f} m")
    for w in m['waypoints']:
        g = w['goal']
        if g[0] is None or g[1] is None:
            continue
        ax.plot(g[0], g[1], 'g*', markersize=12)
        ax.annotate(str(w['name']), (g[0], g[1]), textcoords='offset points', xytext=(5, 5))
    ax.set_title('Mission trajectory (world frame); stars = goals')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.axis('equal')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='best')
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir', help='directory with events.csv and trajectory.csv')
    ap.add_argument('--near-miss', type=float, default=None,
                    help='near-miss threshold in m (default: from run_info.json, else 0.10)')
    ap.add_argument('--collision', type=float, default=None,
                    help='collision threshold in m (default: from run_info.json, else 0.02)')
    ap.add_argument('--hysteresis', type=float, default=0.02,
                    help='m above the threshold before an episode ends (default 0.02)')
    ap.add_argument('--no-plot', action='store_true', help='skip mission.png')
    args = ap.parse_args(argv)

    m = analyse(args.run_dir, args.near_miss, args.collision, args.hysteresis)
    if not m['rows'] and not m['events']:
        print(f'No data in {args.run_dir} (trajectory.csv / events.csv missing or empty).')
    text = report(os.path.basename(os.path.normpath(args.run_dir)), m)
    print(text)
    with open(os.path.join(args.run_dir, 'mission_summary.md'), 'w') as f:
        f.write(text)
    if not args.no_plot and m['rows']:
        png = os.path.join(args.run_dir, 'mission.png')
        if plot(m, png):
            print(f'Wrote {png}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
