#!/usr/bin/env bash
# Record one launch as a video of RViz on a hidden X display (Xvfb), so nothing from the desktop
# is captured. Run on the HOST from the repo root (needs ffmpeg on the host; Xvfb + ROS in the
# distrobox "humble"):
#   bash scripts/gif/record.sh <name> <launch file> <done regex> <timeout s> "<view args>" \
#        "<launch args>" [fixed frame]
# Example:
#   bash scripts/gif/record.sh task_a task_a_waypoints.launch.py mission_done 600 \
#        "--frame map --x 6.75 --y 2.96 --scale 88" ""
# Output: build/gif/<name>/capture.mp4, launch.log (the run's results/ folder is moved there too).
# Then make the GIF with scripts/gif/to_gif.sh.
set -e
NAME=$1; LAUNCH=$2; DONE=$3; TMAX=$4; VIEW=$5; LARGS=$6; FIXED=${7:-map}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
W="$ROOT/build/gif/$NAME"; rm -rf "$W"; mkdir -p "$W"
cat > "$W/inner.sh" <<INNER
cd "$ROOT"; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=48
exec 9>/tmp/amr_sim.lock; flock -n 9 || { echo "another simulation holds the lock"; exit 1; }
python3 scripts/gif/make_rviz_view.py "$W/view.rviz" $VIEW
Xvfb :99 -screen 0 1280x760x24 -nolisten tcp >/dev/null 2>&1 & XP=\$!
setsid ros2 launch amr_bringup $LAUNCH headless:=true rviz:=false run_name:=gif_$NAME $LARGS \
  > "$W/launch.log" 2>&1 & LP=\$!
sleep 3
DISPLAY=:99 setsid rviz2 -d "$W/view.rviz" -f $FIXED --ros-args -p use_sim_time:=true \
  > "$W/rviz.log" 2>&1 & RP=\$!
sleep 6; touch "$W/started"
T0=\$(date +%s)
until grep -aqE "$DONE" "$W/launch.log" || [ \$(( \$(date +%s) - T0 )) -ge $TMAX ]; do sleep 1; done
sleep 4; touch "$W/done"; sleep 2
kill -INT -- -\$LP -\$RP 2>/dev/null; sleep 8; kill -9 -- -\$LP -\$RP 2>/dev/null
pkill -9 -f "ign gazebo"; pkill -9 -f "__node:=|--ros-args"; kill \$XP 2>/dev/null
[ -d results/gif_$NAME ] && mv results/gif_$NAME "$W/run"
true
INNER
distrobox enter humble -- bash "$W/inner.sh" > "$W/inner.out" 2>&1 &
IP=$!
until [ -f "$W/started" ] || ! kill -0 $IP 2>/dev/null; do sleep 1; done
ffmpeg -hide_banner -loglevel error -y -f x11grab -draw_mouse 0 -framerate 10 -video_size 1280x760 -i :99 \
  -c:v libx264 -preset ultrafast -crf 18 -pix_fmt yuv420p "$W/capture.mp4" &
FP=$!
until [ -f "$W/done" ] || ! kill -0 $IP 2>/dev/null; do sleep 1; done
kill -INT $FP; wait $FP 2>/dev/null || true
wait $IP || true
echo "capture: $W/capture.mp4 ($(du -h "$W/capture.mp4" | cut -f1)); log: $W/launch.log"
