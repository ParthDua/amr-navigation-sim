"""Mean and spread of the key numbers over several runs of the same task.

    ros2 run amr_evaluation aggregate_runs results/task_a_run4 results/task_a_run5 ...
    ros2 run amr_evaluation aggregate_runs --out results/summary_task_a.md results/task_a_run*

Uses the same functions as analyze_mission and analyze_odometry (so the numbers match their
per-run summaries) plus coverage.json for Task C runs. Prints one markdown table: one column
per run, then mean, sample standard deviation (n-1) and min-max.
"""

import argparse
import json
import math
import os
import statistics
import sys

from amr_evaluation.analyze_mission import analyse
from amr_evaluation.analyze_odometry import ESTIMATES
from amr_evaluation.metrics import pose_errors, read_csv


def run_numbers(run_dir):
    """Dict metric -> value (None if not available) for one run."""
    m = analyse(run_dir)
    out = {
        'Mission time (s)': m['mission_time'],
        'Path length (m)': m['path_length'],
        'Closest approach (m)': m['min_clearance'],
        'Near-miss episodes': m['near_misses'],
        'Collision episodes': m['collisions'],
        'Safety stop episodes': m['safety_stops'],
        'Dynamic waits (WAIT_DYNAMIC or WAIT_BACKOFF)': m['dynamic_waits'],
        'Time waiting (s)': m['dynamic_wait_time'],
    }
    reached = [w for w in m['waypoints'] if w['outcome'] in ('reached', 'succeeded')]
    errs = [w['pos_err'] for w in reached if w['pos_err'] is not None]
    if m['waypoints']:
        out['Waypoints reached'] = len(reached)
        out['Waypoint error mean (m)'] = sum(errs) / len(errs) if errs else None
        out['Waypoint error max (m)'] = max(errs) if errs else None
    rows = read_csv(os.path.join(run_dir, 'trajectory.csv'))
    for label, est, ref in ESTIMATES:
        r = pose_errors(rows, est, ref)
        if r['n']:
            short = label.split(' ')[0]
            out[f'{short} final error (m)'] = r['final_pos']
            if r['final_yaw'] is not None and short != 'AMCL':
                out[f'{short} final heading error (deg)'] = math.degrees(abs(r['final_yaw']))
    cov = os.path.join(run_dir, 'coverage.json')
    if os.path.isfile(cov):
        with open(cov) as f:
            c = json.load(f)
        for key, name in (('reachable', 'reachable, all motion'),
                          ('reachable_lanes_only', 'reachable, lanes only'),
                          ('floor', 'all floor, all motion')):
            if key in c:
                out[f'Coverage {name} (%)'] = c[key]['coverage_pct']
                out[f'Overlap {name} (%)'] = c[key]['overlap_pct']
    return out


def fmt(v, digits=3):
    if v is None:
        return 'n/a'
    if isinstance(v, int):
        return str(v)
    return f'{v:.{digits}f}'


def table(names, per_run):
    keys = []
    for d in per_run:
        keys += [k for k in d if k not in keys]
    lines = ['| Metric | ' + ' | '.join(names) + ' | Mean | Std (n-1) | Min-max |',
             '|---' * (len(names) + 4) + '|']
    for k in keys:
        vals = [d.get(k) for d in per_run]
        nums = [float(v) for v in vals if v is not None]
        mean = statistics.mean(nums) if nums else None
        std = statistics.stdev(nums) if len(nums) > 1 else None
        rng = f'{fmt(min(nums))}-{fmt(max(nums))}' if nums else 'n/a'
        lines.append(f'| {k} | ' + ' | '.join(fmt(v) for v in vals)
                     + f' | {fmt(mean)} | {fmt(std)} | {rng} |')
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dirs', nargs='+')
    ap.add_argument('--out', help='also write the table to this markdown file')
    args = ap.parse_args(argv)
    names = [os.path.basename(os.path.normpath(d)) for d in args.run_dirs]
    text = table(names, [run_numbers(d) for d in args.run_dirs])
    print(text)
    if args.out:
        with open(args.out, 'w') as f:
            f.write(f'# Runs: {", ".join(names)}\n\n{text}\n\n'
                    'Std = sample standard deviation over the runs (n-1). Same definitions as '
                    'analyze_mission / analyze_odometry / coverage_tracker.\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
