#!/usr/bin/env python3
"""Save the live SLAM map of a world and shift it so that map frame = Gazebo world frame.

Usage (inside the distrobox, while mapping.launch.py world:=<name> is running):
    python3 scripts/save_map.py <name>

Why the shift: slam_toolbox starts its map frame where the robot starts (the spawn pose). The map
image is the same; only the YAML 'origin' (world position of the bottom-left pixel) changes by
+spawn. That is valid because every spawn yaw is 0. After this, waypoints can be written in world
coordinates, and AMCL's initial pose is the spawn pose.

It also removes "speckles" (single occupied pixels with 8 free neighbours; see remove_speckles).
    python3 scripts/save_map.py <name> --clean-only    # only re-run the speckle filter
"""
import os
import subprocess
import sys

import yaml

FREE, OCC = 254, 0   # trinary PGM values written by map_saver_cli


def remove_speckles(pgm_path):
    """Set an occupied pixel to free when all 8 neighbours are free. Such single cells in open
    floor are spurious LiDAR hits; in the static costmap each would be inflated into a 0.45 m
    keep-out blob. Walls (neighbouring occupied pixels) and the map border are never changed.
    Returns the number of pixels changed."""
    with open(pgm_path, 'rb') as f:
        magic = f.readline()
        dims = f.readline()
        while dims.startswith(b'#'):
            dims = f.readline()
        maxval = f.readline()
        data = bytearray(f.read())
    w, h = map(int, dims.split())
    changed = []
    for y in range(1, h - 1):
        for x in range(1, w - 1):
            if data[y * w + x] == OCC and all(
                    data[(y + dy) * w + x + dx] == FREE
                    for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy):
                changed.append(y * w + x)
    for i in changed:
        data[i] = FREE
    with open(pgm_path, 'wb') as f:
        f.write(magic + dims + maxval + bytes(data))
    return len(changed)


ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
name = sys.argv[1]
if len(sys.argv) > 2 and sys.argv[2] == '--clean-only':   # re-run the filter on a saved map
    out = os.path.join(ROOT, 'src/amr_navigation/maps', name)
    print('speckles removed:', remove_speckles(out + '.pgm'))
    sys.exit(0)
worlds = yaml.safe_load(open(os.path.join(ROOT, 'src/amr_bringup/config/worlds.yaml')))
w = worlds[name]
assert w['spawn'][2] == 0.0, 'origin shift assumes spawn yaw 0'
out = os.path.join(ROOT, 'src/amr_navigation/maps', name)
# save_map_timeout (s): how long to wait for a /map message (default 2 s was too short once).
for attempt in range(3):
    r = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', out,
                        '--ros-args', '-p', 'use_sim_time:=true',
                        '-p', 'save_map_timeout:=10.0'])
    if r.returncode == 0:
        break
else:
    sys.exit('map_saver_cli failed 3 times')
print('speckles removed:', remove_speckles(out + '.pgm'))
path = out + '.yaml'
m = yaml.safe_load(open(path))
ox, oy, oth = m['origin']
m['origin'] = [ox + w['spawn'][0], oy + w['spawn'][1], oth]
m['image'] = os.path.basename(m['image'])
with open(path, 'w') as f:
    f.write('# Saved by scripts/save_map.py from slam_toolbox; origin shifted by the spawn pose\n'
            f'# {w["spawn"][:2]} so that map frame = Gazebo world frame.\n')
    yaml.safe_dump(m, f, default_flow_style=None)
print('saved', path, 'origin', m['origin'])
