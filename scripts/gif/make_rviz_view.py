#!/usr/bin/env python3
"""Write an RViz config for recording GIFs: same displays as amr.rviz, no side panels,
a fixed 1280 x 760 window, and a top-down camera on a fixed point (or following the robot).

    python3 scripts/gif/make_rviz_view.py OUT.rviz --frame map --x 6.75 --y 2.96 --scale 88
    python3 scripts/gif/make_rviz_view.py OUT.rviz --frame base_footprint --scale 120

--frame map: camera fixed on (x, y); --frame base_footprint: camera follows the robot.
--scale: pixels per metre (TopDownOrtho).
"""
import argparse
import os
import re

SRC = os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'amr_description', 'rviz',
                   'amr.rviz')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--frame', default='map')
    ap.add_argument('--x', type=float, default=0.0)
    ap.add_argument('--y', type=float, default=0.0)
    ap.add_argument('--scale', type=float, default=80.0)
    ap.add_argument('--depth', action='store_true', help='show the depth-camera points')
    a = ap.parse_args()
    s = open(SRC).read()
    view = s[s.index('  Views:\n    Current:'):s.index('Window Geometry:')]
    new = view
    new = re.sub(r'(\n      Scale: )[-0-9.e]+', rf'\g<1>{a.scale}', new)
    new = re.sub(r'(\n      Target Frame: ).*', rf'\g<1>{a.frame}', new)
    new = re.sub(r'(\n      X: )[-0-9.e]+', rf'\g<1>{a.x}', new)
    new = re.sub(r'(\n      Y: )[-0-9.e]+', rf'\g<1>{a.y}', new)
    s = s.replace(view, new)
    win = s[s.index('Window Geometry:'):]
    w = win
    for key, val in (('Height', 760), ('Width', 1280), ('X', 0), ('Y', 0)):
        w = re.sub(rf'(\n  {key}: )-?\d+', rf'\g<1>{val}', w)
    w = w.replace('Hide Left Dock: false', 'Hide Left Dock: true')
    s = s.replace(win, w)
    if a.depth:
        i = s.index('Name: Depth camera points')
        j = s.index('Value: false', i)
        s = s[:j] + 'Value: true' + s[j + len('Value: false'):]
    open(a.out, 'w').write(s)


if __name__ == '__main__':
    main()
