#!/usr/bin/env python3
"""Render a coverage_tracker grid (results/<run>/coverage.pgm) as a labelled PNG.

    python3 scripts/coverage_png.py results/task_c_run6      (needs matplotlib: distrobox)

Grey levels written by coverage_tracker.write_pgm: 0 = not floor (wall, obstacle, unknown),
60 = floor not covered, 170 = covered once, 255 = covered more than once (overlap).
"""
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib.colors import ListedColormap        # noqa: E402
import numpy as np                                  # noqa: E402


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    parts = data.split(b'\n', 3)                    # P5, "w h", maxval, pixels
    w, h = map(int, parts[1].split())
    return np.frombuffer(parts[3][:w * h], dtype=np.uint8).reshape(h, w)


def main(run_dir):
    img = read_pgm(os.path.join(run_dir, 'coverage.pgm'))
    cls = np.zeros(img.shape, dtype=int)
    cls[img == 60], cls[img == 170], cls[img == 255] = 1, 2, 3
    cmap = ListedColormap(['#303030', '#e8e8e8', '#7fbf7f', '#2f7f2f'])
    fig, ax = plt.subplots(figsize=(10, 3.4))
    ax.imshow(cls, cmap=cmap, vmin=0, vmax=3, interpolation='nearest', origin='lower')  # row 0 = lowest y
    title = 'Coverage grid'
    jpath = os.path.join(run_dir, 'coverage.json')
    if os.path.isfile(jpath):
        with open(jpath) as f:
            s = json.load(f)
        r, rl = s['reachable'], s['reachable_lanes_only']
        title += (f" - reachable floor: {r['coverage_pct']}% covered (lanes only "
                  f"{rl['coverage_pct']}%, overlap {rl['overlap_pct']}%)")
    ax.set_title(title, fontsize=10)
    ax.set_xticks([]), ax.set_yticks([])
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in cmap.colors]
    ax.legend(handles, ['not floor', 'not covered', 'covered once', 'covered 2+ times'],
              loc='upper center', bbox_to_anchor=(0.5, -0.02), ncol=4, fontsize=8, frameon=False)
    fig.tight_layout()
    out = os.path.join(run_dir, 'coverage.png')
    fig.savefig(out, dpi=120)
    print(f'Wrote {out}')


if __name__ == '__main__':
    main(sys.argv[1])
