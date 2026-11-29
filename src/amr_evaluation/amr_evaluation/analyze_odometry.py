"""EKF vs raw wheel odometry, both against ground truth.

    python3 -m amr_evaluation.analyze_odometry results/<run_name>
    ros2 run amr_evaluation analyze_odometry results/<run_name>

Reads <run_dir>/trajectory.csv, prints a markdown table, writes odometry_summary.md and
odometry.png into the run directory.

Wheel odometry and the EKF are in the odom frame, so they are compared with the ground
truth expressed in the odom frame (gt_odom_* columns, see geometry.world_to_odom).
AMCL (if it ran) is in the map = world frame, so it is compared with gt_* directly.
"""

import argparse
import math
import os
import sys

from amr_evaluation.metrics import fmt, pose_errors, read_csv, xy_series
from amr_evaluation.plotting import get_pyplot

# (label, estimate column prefix, reference column prefix)
ESTIMATES = [
    ('Wheel odometry', 'wheel', 'gt_odom'),
    ('EKF (wheel + IMU)', 'ekf', 'gt_odom'),
    ('AMCL (map frame)', 'amcl', 'gt'),
]


def summary_table(results):
    lines = [
        '| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) '
        '| RMS pos err (m) | Max pos err (m) | Final err per m travelled |',
        '|---|---|---|---|---|---|---|---|',
    ]
    for label, r in results:
        yaw = None if r['final_yaw'] is None else math.degrees(r['final_yaw'])
        per_m = None if r['err_per_m'] is None else 100.0 * r['err_per_m']
        lines.append(
            f"| {label} | {r['n']} | {fmt(r['path_length'], 2)} | {fmt(r['final_pos'])} "
            f"| {fmt(yaw, 2)} | {fmt(r['rms_pos'])} | {fmt(r['max_pos'])} "
            f"| {fmt(per_m, 2, ' %')} |")
    return '\n'.join(lines)


def plot(rows, results, path):
    plt = get_pyplot()
    if plt is None:
        return False
    fig, (ax_xy, ax_err) = plt.subplots(1, 2, figsize=(12, 5))

    for prefix, label, style in [('gt_odom', 'ground truth', 'k-'),
                                 ('wheel', 'wheel odometry', 'r--'),
                                 ('ekf', 'EKF', 'b-')]:
        xs, ys = xy_series(rows, prefix)
        if xs:
            ax_xy.plot(xs, ys, style, label=label, linewidth=1.2)
    ax_xy.set_title('Trajectories in the odom frame')
    ax_xy.set_xlabel('x (m)')
    ax_xy.set_ylabel('y (m)')
    ax_xy.axis('equal')
    ax_xy.grid(True, alpha=0.3)
    ax_xy.legend()

    for label, r in results:
        if r['n']:
            ax_err.plot(r['t'], r['err'], label=label, linewidth=1.2)
    ax_err.set_title('Position error vs ground truth')
    ax_err.set_xlabel('sim time (s)')
    ax_err.set_ylabel('error (m)')
    ax_err.grid(True, alpha=0.3)
    ax_err.legend()

    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir', help='directory with trajectory.csv')
    ap.add_argument('--no-plot', action='store_true', help='skip odometry.png')
    args = ap.parse_args(argv)

    traj = os.path.join(args.run_dir, 'trajectory.csv')
    rows = read_csv(traj)
    if not rows:
        print(f'No data: {traj} is missing or empty.')
    results = [(label, pose_errors(rows, est, ref)) for label, est, ref in ESTIMATES]
    # AMCL only if it ran; wheel and EKF always (n/a rows show what is missing).
    results = [(lbl, r) for lbl, r in results if r['n'] or not lbl.startswith('AMCL')]

    table = summary_table(results)
    print(table)
    text = (f'# Odometry summary: {os.path.basename(os.path.normpath(args.run_dir))}\n\n'
            f'{table}\n\n'
            'Final error = distance between estimate and ground truth at the last sample. '
            'RMS/max over all samples. "Per m travelled" = final error / ground-truth '
            'path length.\n')
    with open(os.path.join(args.run_dir, 'odometry_summary.md'), 'w') as f:
        f.write(text)

    if not args.no_plot and rows:
        png = os.path.join(args.run_dir, 'odometry.png')
        if plot(rows, results, png):
            print(f'Wrote {png}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
