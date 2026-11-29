#!/usr/bin/env bash
# Run one task launch headless until a "done" line appears in its log, then stop everything.
# Run inside the distrobox from the repo root (results/ is written relative to it):
#   bash scripts/run_headless.sh <launch file> <run_name> <done regex> <timeout s> [launch args...]
# Example:
#   bash scripts/run_headless.sh task_a_waypoints.launch.py task_a_run1 '"event": "mission_done"' 900
# The log goes to results/<run_name>/launch.log.
LAUNCH=$1; RUN=$2; DONE=$3; TMAX=$4; shift 4
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-45}
# One simulator at a time: two on one ROS domain corrupt each other's TF.
exec 9>/tmp/amr_sim.lock
flock -n 9 || { echo "another simulation run holds /tmp/amr_sim.lock"; exit 1; }
mkdir -p "results/$RUN"
LOG="results/$RUN/launch.log"
# setsid: the launch gets its own process group, so it can be stopped as a whole.
setsid ros2 launch amr_bringup "$LAUNCH" headless:=true rviz:=false run_name:="$RUN" "$@" \
  > "$LOG" 2>&1 &
LP=$!
T0=$(date +%s)
while true; do
  if grep -aqE "$DONE" "$LOG"; then echo "DONE after $(( $(date +%s) - T0 )) s (wall)"; break; fi
  if ! kill -0 $LP 2>/dev/null; then echo "launch exited early"; break; fi
  if [ $(( $(date +%s) - T0 )) -ge "$TMAX" ]; then echo "TIMEOUT after $TMAX s"; break; fi
  sleep 2
done
sleep 3                      # let loggers write their last rows
kill -INT -- -$LP 2>/dev/null
for i in $(seq 1 15); do kill -0 $LP 2>/dev/null || break; sleep 1; done
kill -9 -- -$LP 2>/dev/null
pkill -9 -f "ign gazebo" 2>/dev/null; pkill -9 -f "__node:=|--ros-args" 2>/dev/null
sleep 2
echo "log: $LOG"
