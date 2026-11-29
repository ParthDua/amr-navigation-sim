#!/usr/bin/env bash
# Build the SLAM maps for the task worlds, headless. Run inside the distrobox from the repo root:
#   bash scripts/build_maps.sh rooms branches coverage
# Each world: mapping.launch.py (slam_toolbox + Nav2 + explore route) -> wait for EXPLORE_DONE ->
# save_map.py -> stop everything.
ROOT=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
LOGDIR=${LOGDIR:-/tmp/amr_maps}; mkdir -p "$LOGDIR"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-44}
# Only one mapping run at a time: two simulators on one ROS domain corrupt each other's TF.
exec 9>/tmp/amr_build_maps.lock
flock -n 9 || { echo "another build_maps.sh is running; stop it first"; exit 1; }
for W in "$@"; do
  echo "== mapping $W (log $LOGDIR/$W.log)"
  ros2 launch amr_bringup mapping.launch.py world:=$W headless:=true > "$LOGDIR/$W.log" 2>&1 &
  LP=$!
  for i in $(seq 1 600); do grep -q "EXPLORE_DONE" "$LOGDIR/$W.log" && break; sleep 1; done
  grep -o "EXPLORE_DONE.*" "$LOGDIR/$W.log" || echo "explore did not finish in 600 s"
  sleep 6   # let slam_toolbox publish its last map update (map_update_interval 5 s)
  python3 "$ROOT/scripts/save_map.py" "$W"
  kill -INT $LP; sleep 8
  pkill -9 -f "gazebo" ; pkill -9 -f "ros-args" ; sleep 3
done
