#!/usr/bin/env python3
"""Two README GIFs drawn from recorded runs (no simulator needed; run inside the distrobox):

    python3 scripts/gif/data_gifs.py odometry results/task_a_run20 docs/media/odometry_drift.gif
    python3 scripts/gif/data_gifs.py coverage results/task_c_run6 docs/media/coverage_fill.gif

odometry: ground truth, wheel odometry and EKF in the odom frame (trajectory.csv columns gt_odom_*,
          wheel_*, ekf_*), drawn as they grow, with the current position error of each.
coverage: the cleaned area filling in, from the ground-truth pose and the cleaning footprint of
          config/task_c.yaml (0.5 x 0.4 m, 0.18 m ahead of the axle), over the saved map. A cell
          is "2+" once two different segments covered it, with coverage_tracker's segment rule
          rebuilt from events.csv (lane i -> i, the lane change into lane i -> 1000 + i). The
          exact percentages are coverage_tracker's (coverage.json), not this animation's.
"""
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

FPS = 10


def read_rows(run):
    with open(os.path.join(run, 'trajectory.csv')) as f:
        return list(csv.DictReader(f))


def num(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def read_map(yaml_path):
    """(image rows top-down, (x0, y0, x1, y1)) of a map_server map (P5 pgm)."""
    meta = {}
    for line in open(yaml_path):
        if ':' in line and not line.lstrip().startswith('#'):
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    data = open(os.path.join(os.path.dirname(yaml_path), meta['image']), 'rb').read()
    parts, i = [], 0
    while len(parts) < 4:                       # magic, width, height, maxval (skip comments)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            i = data.index(b'\n', i) + 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    w, h = int(parts[1]), int(parts[2])
    px = data[i + 1:i + 1 + w * h]
    img = [[px[r * w + c] for c in range(w)] for r in range(h)]
    return img, (ox, oy, ox + w * res, oy + h * res)


def odometry(run, out, seconds=20):
    rows = read_rows(run)
    keys = [('gt_odom', 'ground truth', 'black'), ('wheel', 'wheel odometry', 'tab:red'),
            ('ekf', 'EKF (wheel + gyro)', 'tab:blue')]
    data = {k: [] for k, _, _ in keys}
    ts = []
    for r in rows:
        vals = {k: (num(r.get(k + '_x')), num(r.get(k + '_y'))) for k, _, _ in keys}
        if any(None in v for v in vals.values()):
            continue
        ts.append(num(r['t']))
        for k in data:
            data[k].append(vals[k])
    n = len(ts)
    frames = list(range(1, n, max(1, n // (seconds * FPS)))) + [n]
    allx = [p[0] for k in data for p in data[k]]
    ally = [p[1] for k in data for p in data[k]]
    fig, ax = plt.subplots(figsize=(8, 4.6), dpi=80)
    lines = {k: ax.plot([], [], color=c, lw=2 if k != 'gt_odom' else 1.5, label=lab)[0]
             for k, lab, c in keys}
    dots = {k: ax.plot([], [], 'o', color=c, ms=6)[0] for k, _, c in keys}
    ax.set_xlim(min(allx) - 0.5, max(allx) + 0.5)
    ax.set_ylim(min(ally) - 0.5, max(ally) + 0.5)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m, odom frame)')
    ax.set_ylabel('y (m)')
    ax.legend(loc='upper left', fontsize=9)
    title = ax.set_title('')
    name = os.path.basename(os.path.normpath(run))

    def draw(i):
        for k in data:
            xs, ys = zip(*data[k][:i])
            lines[k].set_data(xs, ys)
            dots[k].set_data([xs[-1]], [ys[-1]])
        g = data['gt_odom'][i - 1]
        e = {k: math.hypot(data[k][i - 1][0] - g[0], data[k][i - 1][1] - g[1])
             for k in ('wheel', 'ekf')}
        title.set_text(f'{name}, t = {ts[i - 1]:5.0f} s   position error: wheel '
                       f'{e["wheel"]:.2f} m, EKF {e["ekf"]:.2f} m')
        return list(lines.values()) + list(dots.values()) + [title]

    anim = FuncAnimation(fig, draw, frames=frames, blit=False)
    anim.save(out, writer=PillowWriter(fps=FPS))


def coverage(run, out, seconds=20):
    rows = read_rows(run)
    with open(os.path.join(run, 'events.csv')) as f:
        events = [(num(r['t']), json.loads(r['json'])) for r in csv.DictReader(f)
                  if r['source'] == 'mission']
    t_start = next(t for t, e in events if e.get('event') == 'mission_start')
    t_done = next(t for t, e in events if e.get('event') == 'mission_done')
    plan = next(e for t, e in events if e.get('event') == 'coverage_plan')
    lane_events = sorted((t, (1000 if e['event'] == 'lane_change' else 0) + e['lane'])
                         for t, e in events if 'lane' in e)
    cell, hw, hl, off = 0.05, 0.25, 0.20, 0.18
    poses = [(num(r['t']), num(r['gt_x']), num(r['gt_y']), num(r['gt_yaw'])) for r in rows]
    poses = [p for p in poses if None not in p and t_start <= p[0] <= t_done]
    cells = {}

    def mark(t, X, Y, yaw):
        seg = None
        for te, sid in lane_events:
            if te > t:
                break
            seg = sid
        if seg is None:
            return
        cx, cy = X + off * math.cos(yaw), Y + off * math.sin(yaw)
        for a in range(9):
            for b in range(11):
                u, v = -hl + a * 2 * hl / 8, -hw + b * 2 * hw / 10
                px = cx + u * math.cos(yaw) - v * math.sin(yaw)
                py = cy + u * math.sin(yaw) + v * math.cos(yaw)
                cells.setdefault((int(math.floor(px / cell)), int(math.floor(py / cell))),
                                 set()).add(seg)

    n = len(poses)
    frames = list(range(1, n, max(1, n // (seconds * FPS)))) + [n]
    fig, ax = plt.subplots(figsize=(9, 3.4), dpi=80)
    img, (mx0, my0, mx1, my1) = read_map('src/amr_navigation/maps/coverage.yaml')
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=(mx0, mx1, my0, my1), origin='upper')
    for (x0, y0), (x1, y1) in plan['lanes_world']:
        ax.plot([x0, x1], [y0, y1], '--', color='tab:green', lw=1)
    once = ax.scatter([], [], s=9, marker='s', color='#66c2a5', label='cleaned once')
    more = ax.scatter([], [], s=9, marker='s', color='#fc8d62', label='cleaned 2+ times')
    robot, = ax.plot([], [], 'o', color='tab:blue', ms=8, label='robot')
    ax.set_xlim(mx0, mx1)
    ax.set_ylim(my0, my1)
    ax.set_aspect('equal')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=4, fontsize=9, frameon=False)
    title = ax.set_title('')
    done = [0]

    def draw(i):
        for p in poses[done[0]:i]:
            mark(*p)
        done[0] = i
        o = [((k[0] + 0.5) * cell, (k[1] + 0.5) * cell) for k, s in cells.items() if len(s) == 1]
        m = [((k[0] + 0.5) * cell, (k[1] + 0.5) * cell) for k, s in cells.items() if len(s) > 1]
        once.set_offsets(o or [[float('nan'), float('nan')]])
        more.set_offsets(m or [[float('nan'), float('nan')]])
        t, X, Y, _ = poses[i - 1]
        robot.set_data([X], [Y])
        title.set_text(f'Task C coverage ({plan["n_lanes"]} lanes, dashed), t = '
                       f'{t - t_start:4.0f} s')
        return [once, more, robot, title]

    anim = FuncAnimation(fig, draw, frames=frames, blit=False)
    anim.save(out, writer=PillowWriter(fps=FPS))


if __name__ == '__main__':
    kind, run, out = sys.argv[1:4]
    {'odometry': odometry, 'coverage': coverage}[kind](run, out)
    print(out, f'{os.path.getsize(out) / 1e6:.1f} MB')
