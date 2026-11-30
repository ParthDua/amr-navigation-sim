# 07 Evaluation: metrics_logger, square_drive, analysis scripts

Package: `src/amr_evaluation`. Files:

| File | What it is |
|---|---|
| `amr_evaluation/geometry.py` | Pure maths (no ROS): yaw from a quaternion, angle wrap, world -> odom transform, LiDAR footprint clearance. |
| `amr_evaluation/metrics.py` | Pure analysis maths (no ROS, no numpy): CSV reading, pose errors, episode counting, safety stops, waypoint errors. |
| `amr_evaluation/square_pattern.py` | The open-loop square as a timetable of (duration, vx, wz) segments. Pure. |
| `amr_evaluation/metrics_logger.py` | ROS node: subscribes to everything, writes `trajectory.csv`, `events.csv`, `run_info.json`. |
| `amr_evaluation/square_drive.py` | ROS node: drives the square on `/cmd_vel` for the EKF test, then exits. |
| `amr_evaluation/analyze_odometry.py` | Script: wheel odometry and EKF vs ground truth -> `odometry_summary.md`, `odometry.png`. |
| `amr_evaluation/analyze_mission.py` | Script: waypoint errors, mission time, near-misses, collisions, safety stops -> `mission_summary.md`, `mission.png`. |
| `amr_evaluation/plotting.py` | Imports matplotlib if it exists; otherwise plots are skipped with a message. |
| `config/metrics.yaml` | All parameters of `metrics_logger` and `square_drive`. |
| `launch/metrics.launch.py` | Starts `metrics_logger`. Args: `run_name`, `output_dir`, `use_sim_time`, `metrics_params`. Task launch files include it. |
| `test/test_geometry.py`, `test/test_metrics.py`, `test/test_square_pattern.py` | 59 pytest cases. |

## 1. Concept: measure, don't guess

The report needs numbers: how close did the robot get to each waypoint, how long did the
mission take, did it hit anything, is the EKF better than raw wheel odometry, what share
of the corridor was covered. Each number needs:

1. a **reference** that is known to be true (Gazebo's ground truth),
2. a **recording** of what happened (the CSV files), and
3. a **calculation** that anyone can re-run on the recording (the analysis scripts).

Recording and calculation are separate on purpose. The logger only writes down raw values;
all the judgement (thresholds, windows, episode rules) is in the scripts. So if a threshold
is changed, the old recordings can be re-analysed without running the simulation again,
and the maths can be unit-tested with tiny hand-made CSV files whose answers are known.

### Why ground truth is used ONLY for evaluation

`/ground_truth/odom` is the exact pose straight from Gazebo. A real robot doesn't have
this. If any navigation node (EKF, AMCL, Nav2, missions) read it, the robot would be
"cheating" and every result would look better than a real robot could do. So the rule is:
**only `metrics_logger` subscribes to `/ground_truth/odom`.** It is the referee, not a
player. (Check: `ros2 topic info /ground_truth/odom -v` should list exactly one
subscriber, `metrics_logger`.)

## 2. Frames and the spawn transform

| Topic | Frame | Starts at |
|---|---|---|
| `/ground_truth/odom` | `world` | Gazebo's origin |
| `/amcl_pose` | `map` (= `world` in this project) | Gazebo's origin |
| `/odom/wheel`, `/odometry/filtered` | `odom` | the robot's spawn pose (0, 0, 0) |

Wheel odometry and the EKF say "I have moved 1.2 m forward since I started", not "I am at
world (3.2, 1.0)". To compare them with ground truth, the ground truth must be written in
the **odom frame**: the frame whose origin is the spawn pose (x0, y0, yaw0).

World -> odom (`geometry.world_to_odom`):

```
dx, dy   = x - x0, y - y0                       # 1. move the origin to the spawn point
x_odom   =  cos(yaw0) * dx + sin(yaw0) * dy     # 2. rotate by -yaw0
y_odom   = -sin(yaw0) * dx + cos(yaw0) * dy
yaw_odom = wrap(yaw - yaw0)                     # wrap into (-pi, pi]
```

Worked example: spawned at world (1, 2) facing world +y (yaw0 = 90 deg).

- Robot at world (1, 3): dx = 0, dy = 1, so x_odom = 0*0 + 1*1 = 1, y_odom = -1*0 + 0*1 = 0.
  One metre straight ahead. Correct.
- Robot at world (0, 2): dx = -1, dy = 0, so x_odom = 0, y_odom = 1. One metre to the
  robot's left (world -x is "left" when you face +y). Correct.

Where does the spawn pose come from? Two options (params in `config/metrics.yaml`):

- `spawn_from_first_gt: true` (default): the first ground-truth message *is* the spawn
  pose. Only right if the logger starts **before the robot moves** (the task launch files
  start it together with the simulation). The logger writes the pose it used into
  `run_info.json` and an event `spawn_from_first_gt` into `events.csv`.
- `spawn_from_first_gt: false`: use `spawn_x`, `spawn_y`, `spawn_yaw` (must match the
  spawn arguments of the world launch).

## 3. What is recorded

### trajectory.csv (one row every 1/`rate` s = 0.1 s of sim time)

| Columns | Source | Meaning |
|---|---|---|
| `t` | node clock | sim time in seconds (`use_sim_time: true`) |
| `gt_x, gt_y, gt_yaw` | `/ground_truth/odom` | true pose, world frame |
| `gt_odom_x, gt_odom_y, gt_odom_yaw` | computed | true pose in the odom frame (section 2) |
| `wheel_*` | `/odom/wheel` | noisy wheel odometry, odom frame |
| `ekf_*` | `/odometry/filtered` | EKF (wheel + IMU), odom frame |
| `amcl_*` | `/amcl_pose` | AMCL, map frame; empty if AMCL isn't running |
| `cmd_vx, cmd_wz` | `/cmd_vel` | what the planner / teleop asked for |
| `safe_vx, safe_wz` | `/cmd_vel_safe` | what the safety gate let through (what Gazebo runs) |
| `min_clearance` | `/scan` | closest LiDAR point to the robot's footprint, m (section 4); `inf` if nothing in range |
| `min_ultrasonic` | 4 x `/ultrasonic/*/range` | smallest of the four ultrasonic ranges, m |
| `safety_state` | `/safety/status` | e.g. `OK`, `SLOW`, `STOP_FRONT` |

Each row uses the **latest** message of each topic. If that message is older than
`stale_timeout` (1.0 s), the cell is **empty**. So a dead topic shows as a gap, not as a
frozen old value (during a LiDAR dropout `min_clearance` is empty, not "still 0.8 m").

### events.csv (t, source, json)

- `source = mission`: every `/mission/events` message, **verbatim**, with the time it was
  received (`t`, same clock as the trajectory).
- `source = safety`: the full `/safety/status` JSON, but **only when the state changes**
  (the gate publishes 20 times a second; changes are what matter).
- `source = logger`: the logger's own notes (`spawn_from_first_gt`, `logger_stop`).

### run_info.json

Parameters used (thresholds, footprint, LiDAR offset) and the spawn pose. The analysis
reads the thresholds from here, so it uses what the run was recorded with.

### Not losing data

Files are opened line-buffered (each row goes to the OS as soon as it is written) and
about once a second the logger calls `flush()` + `os.fsync()`, so even a crash or a
`kill -9` loses at most ~1 s. On Ctrl-C it writes `logger_stop`, syncs and closes.

## 4. Footprint clearance ("closest approach")

The robot is a rectangle in `base_footprint`: x from -0.12 to +0.48, y from -0.25 to +0.25.
The LiDAR (`lidar_link`) sits at (+0.25, 0) with no rotation.

For each scan (`geometry.min_footprint_clearance`):

1. **Skip invalid beams**: NaN, inf, `r < range_min`, `r > range_max` (no return, not an obstacle).
2. **Beam -> point in lidar_link**: angle `a = angle_min + i * angle_increment`,
   point `(r cos a, r sin a)`.
3. **lidar_link -> base_footprint**: add the offset: `(0.25 + r cos a, 0 + r sin a)`.
4. **Point -> rectangle distance**:
   ```
   dx = max(x_min - px, 0, px - x_max)    # how far outside in x (0 if between)
   dy = max(y_min - py, 0, py - y_max)    # how far outside in y
   d  = sqrt(dx^2 + dy^2)                 # 0 if inside or on the edge
   ```
   Beside an edge one of dx, dy is 0, so d is the straight distance to that edge. Off a
   corner both are positive, so d is the distance to the corner (3-4-5 example in the
   tests: 0.03 past the front and 0.04 past the side gives 0.05).
5. `min_clearance` = the smallest d over all beams.

Why the offset matters: a wall 0.33 m ahead of the LiDAR is only 0.33 + 0.25 - 0.48 =
**0.10 m** from the front bumper. Using the raw range (0.33) would hide a near-miss.

- **Near-miss episode**: `min_clearance < near_miss_threshold` (0.10 m).
- **Collision episode**: `min_clearance < collision_threshold` (0.02 m). 2 cm, not 0,
  because the simulated LiDAR has noise: a robot touching a wall can read +1 cm.

**Episodes, not samples.** Brushing past a wall for 2 s is 20 samples below the threshold
but one near-miss. `metrics.count_episodes` counts a new episode when the value drops
below the threshold, and the episode only ends when it is back above
`threshold + hysteresis` (0.02 m). Without hysteresis, noise around 0.10 m (0.099, 0.101,
0.099) would count as several episodes. A collision episode is also a near-miss episode.

## 5. The metrics, exactly

### EKF vs raw odometry (`analyze_odometry`)

For each estimate (wheel, EKF; AMCL too if it ran) over the rows where both the estimate
and the reference exist:

| Metric | Formula |
|---|---|
| position error e_k | `hypot(est_x - gt_odom_x, est_y - gt_odom_y)` at row k |
| final position error | e at the last row |
| final yaw error | `abs(wrap(est_yaw - gt_odom_yaw))` at the last row |
| RMS position error | `sqrt(mean(e_k^2))` |
| max position error | `max(e_k)` |
| ground-truth path length L | sum of `hypot` steps between consecutive gt_odom points |
| error per metre travelled | final error / L (printed as %) |

AMCL is compared with `gt_*` (world), not `gt_odom_*`, because AMCL is in the map frame.

The test drive is `square_drive`: 2 laps of a 2 m square, 0.3 m/s, turns at 0.5 rad/s,
open loop (it doesn't look where it is). The path won't be a perfect square (acceleration,
slip, timer steps), and that doesn't matter: both estimates are compared with the
ground truth of the path that was actually driven. A square is a good test because
wheel odometry's main weakness is **heading** error from turning (wheel slip, wheel
separation error), and a heading error turns into a growing position error on every
following side. The IMU gyro measures turning directly, so the EKF should drift less.

Turn timing detail: the node publishes at 20 Hz, so a turn can last up to one tick
(0.05 s) longer than planned: 0.05 x 0.5 rad/s = 0.025 rad (1.4 deg) per turn. Fine for
this test, because nothing assumes the square is perfect.

### Mission metrics (`analyze_mission`)

**Analysis window**: from the first `mission_start` event to the first `mission_done`
after it (whole recording if there is no `mission_start`; to the end if no
`mission_done`). Near-misses, collisions, min clearance, min ultrasonic, path length and
safety stops are counted **inside the window only**. This matters: at start-up the safety
gate says `STOP_LIDAR_DROPOUT` until the first scan arrives, which is not a mission fault.

| Metric | How |
|---|---|
| mission time | `t(mission_done) - t(mission_start)` (receive times, sim seconds) |
| waypoint position error | for each event that has a `goal` and a result (`reached` / `outcome` field, or `reached` in the event name): ground truth interpolated at the event's receive time, `hypot(gt_x - goal_x, gt_y - goal_y)`. Goals are in the map frame = world, so world ground truth is used. |
| waypoint heading error | `abs(wrap(gt_yaw - goal_yaw))` if the goal has a yaw |
| closest approach | min of `min_clearance` in the window |
| near-misses / collisions | episodes (section 4) in the window |
| min ultrasonic | min of `min_ultrasonic` in the window |
| safety stop episodes | `safety` events: entering any `STOP_*` state from a non-stop state starts one episode (STOP_FRONT -> STOP_NO_SENSOR_DATA is the same episode); only episodes starting in the window count |
| time in safety stop | sum of stop episode durations, clipped to the window |
| ground-truth path length | sum of steps of (gt_x, gt_y) in the window |

Interpolation: the event can arrive between two 10 Hz rows; the pose is interpolated
linearly between them (yaw along the short way round, through `wrap`). At 0.3 m/s the
robot moves 3 cm per row, so this matters at the cm level.

Expected size of the waypoint error: Nav2 declares success when the robot is within its
goal tolerance (`xy_goal_tolerance`), so errors up to that tolerance are "normal". The
metric shows how much of the tolerance is used and whether localisation is off (AMCL
thinks it's there, ground truth says otherwise).

## 6. How to run

```bash
colcon build --symlink-install --packages-select amr_evaluation
source install/setup.bash
```

**Recording** (normally the task launch file includes `metrics.launch.py`):

```bash
ros2 launch amr_evaluation metrics.launch.py run_name:=task_a_run1 output_dir:=$HOME/amr_results
# ... run the task ... then Ctrl-C (or stop the whole launch). Files are already on disk.
```

A relative `output_dir` (default `results`) is relative to the directory you launch from.
`run_name:=''` (default) uses a timestamp like `20261130_081500`.

**EKF vs odometry test** (simulation + EKF + safety gate already running, robot in free space):

```bash
ros2 launch amr_evaluation metrics.launch.py run_name:=ekf_square &
ros2 run amr_evaluation square_drive --ros-args -p use_sim_time:=true \
    --params-file $(ros2 pkg prefix amr_evaluation)/share/amr_evaluation/config/metrics.yaml
# square_drive logs SQUARE_DONE and exits after ~80 s; then stop the logger (Ctrl-C / kill -INT)
ros2 run amr_evaluation analyze_odometry results/ekf_square
```

To change the square, edit the YAML or add a second `--params-file` with only the changed
values (in my smoke test, `-p side:=...` after the YAML did not override it).

**Analysis** (plain Python, no ROS needed, works on any copy of the run folder):

```bash
python3 -m amr_evaluation.analyze_odometry results/task_a_run1     # or: ros2 run amr_evaluation analyze_odometry ...
python3 -m amr_evaluation.analyze_mission  results/task_a_run1 [--near-miss 0.10 --collision 0.02 --hysteresis 0.02 --no-plot]
```

(`python3 -m` needs `src/amr_evaluation` on `PYTHONPATH` or the workspace sourced.)
Outputs go into the run folder: `odometry_summary.md`, `odometry.png`,
`mission_summary.md`, `mission.png`. Without matplotlib the tables are still written.
Missing columns or events give `n/a`, never a crash.

**Tests**: `python3 -m pytest src/amr_evaluation/test -q` (from the workspace root).

## 7. Limitations (be honest about these in the report)

- **2D LiDAR plane.** Clearance comes from one horizontal LiDAR slice. An obstacle lower
  than the LiDAR (a low box, a step) or higher (a table top) is invisible to it, so the
  robot can hit it with `min_clearance` still large. That is why `min_ultrasonic` is
  logged too (but ultrasonic ranges are measured from each sensor face along a cone, not
  from the footprint, so they are not the same number).
- **Not a contact sensor.** "Collision" means "LiDAR says within 2 cm". A real contact
  measure would be a Gazebo contact sensor on the chassis (not used: more plugins, more
  bridging; a possible P2).
- **LiDAR self-hits.** If any LiDAR beams hit the robot's own body (e.g. a mast behind the
  LiDAR), those points are inside the footprint and give clearance 0 (fake collisions).
  Check once in free space that `min_clearance` is not near 0; if it is, raise the
  LiDAR's `range_min` or ignore that angle sector.
- **Time alignment.** Each row takes the latest message of each topic, which can be up to
  20 ms (50 Hz odometry) or 33 ms (30 Hz EKF) old. At 0.3 m/s that is up to 1 cm of
  apparent error. Using the header stamps and interpolating would remove it.
- **Spawn pose from the first ground-truth sample** is wrong if the robot moved before the
  logger started. Then set `spawn_from_first_gt: false` and the spawn params.
- **Odom frame assumption.** The transform assumes the wheel odometry and the EKF start at
  (0, 0, 0) exactly at the spawn pose (true if they start with the simulation, before any
  motion).
- **Map = world.** AMCL and waypoint goals are compared with world ground truth. This is
  only right if the map frame really equals the world frame (map origin aligned with
  Gazebo's origin). A SLAM map normally starts at the robot's start pose; if that is not
  the world origin there is a constant offset, visible as a constant AMCL error.
- **Event time is the receive time**, not the time the mission node decided "reached".
  The delay is milliseconds (same machine), much smaller than the 10 Hz row spacing.
- **Open-loop square.** Repeatability depends on the simulation; run it 2-3 times and give
  the spread, not one number.

## 8. Smoke test (no Gazebo)

Done with fake publishers (`ROS_DOMAIN_ID=78`): a fake `/clock`, ground truth spawned at
world (2, 1, 90 deg) driving at 0.2 m/s, wheel odometry drifting sideways 5 cm/s, EKF with
a constant 2 cm offset, a wall 0.4 m in front of the LiDAR then 0.3 m from t = 3 s, safety
state OK then STOP_FRONT, three mission events. Results: spawn detected (2.000, 1.004,
1.571); `gt_odom_x` grows along x with `gt_odom_y = 0` although the robot moves along
world +y (rotation correct); clearance 0.170 m then 0.070 m (0.4 + 0.25 - 0.48 = 0.17 and
0.3 + 0.25 - 0.48 = 0.07, offset correct); one near-miss, one safety stop, mission time
3.0 s, 0.5 s in safety stop; wheel error growing with time (5 cm per second of driving)
while the EKF error stays at 0.024 m, as constructed. After a `kill -9` of the launch
process the CSVs still held every row up to the last second (the fsync works).
`square_drive` published at 20 Hz, followed the drive/turn timetable, logged SQUARE_DONE
and exited by itself.

Scripting tip: a job started with `&` in a non-interactive bash script ignores SIGINT, so
`kill -INT $!` does nothing and the logger never writes `logger_stop`. Run the node
directly (not through `ros2 run`/`ros2 launch` wrappers) and send SIGINT to its PID, or
stop it from an interactive terminal with Ctrl-C.

## 9. Interview questions

1. *Why not let the EKF or AMCL use `/ground_truth/odom`?* It doesn't exist on a real
   robot; using it would make every result look better than reality. It's the referee.
2. *Why transform ground truth into the odom frame instead of odometry into the world?*
   Either works (it's the same rigid transform, inverted). Moving the one true signal into
   the estimates' frame keeps the estimates exactly as the robot saw them.
3. *Derive the world -> odom formula.* Subtract the spawn position, rotate by -yaw0
   (rotation matrix [[c, s], [-s, c]]), subtract yaw0 from the heading and wrap.
4. *Why wrap the yaw error?* 179 deg vs -179 deg is a 2 deg error, not 358 deg.
5. *A wall reads 0.33 m on the front beam. How close is the bumper?* 0.33 + 0.25 - 0.48
   = 0.10 m.
6. *Why count episodes with hysteresis?* One brush past a wall is one event, and noise
   around the threshold must not count many times.
7. *Why is the collision threshold 2 cm and not 0?* LiDAR noise; and the 2D plane can't
   see everything anyway, so it's an approximation, not contact detection.
8. *Why "error per metre travelled"?* Odometry error grows with distance; normalising
   lets you compare runs of different length (and with datasheet numbers like "1 % drift").
9. *Why is the start-up STOP_LIDAR_DROPOUT not counted as a safety stop?* It is outside
   the mission window: the gate has simply not received a scan yet.
10. *How would you make the logger crash-proof?* Line buffering plus periodic `fsync`;
    the analysis tolerates a missing last line.
11. *What would you change for a real robot?* Ground truth from a motion-capture system
    or surveyed markers instead of Gazebo; contact/bumper sensors for collisions.

## 10. Live-change ideas

- Change `near_miss_threshold` and re-run only the analysis: `analyze_mission run --near-miss 0.15`.
- Add RMS heading error to the odometry table (it's already computed: `rms_yaw`).
- Report near-misses per metre of path.
- Use message header stamps instead of receive times for the rows (interpolate each topic).
- Add a "time to first waypoint" metric from the events.

## 11. Rebuild from scratch (checklist)

1. **`geometry.py`**: `wrap_angle` (atan2(sin, cos)), `quat_to_yaw`
   (`atan2(2(wz + xy), 1 - 2(y^2 + z^2))`), `world_to_odom` (section 2),
   `point_to_rect_distance` (dx/dy clamp + hypot), `scan_points` (skip invalid, add
   offset), `min_footprint_clearance` (min, inf if none).
2. **Tests** for those: inside / edge / corner = 0, beside each edge, off a corner (3-4-5),
   scan beams at 0/90/180 deg with the offset, invalid readings, rotated spawn.
3. **`metrics.py`**: `to_float` (empty -> None), `read_csv`, `read_events` (bad JSON ->
   data None), `path_length`, `pose_errors`, `count_episodes(values, thr, hyst)`,
   `safety_stops(events, t0, t1)`, `mission_window`, `interpolate_pose`,
   `waypoint_errors`. Test them on a 5-row hand-made run with known answers.
4. **`metrics_logger.py`**: declare params (YAML defaults), open the two CSVs
   line-buffered and write headers, subscriptions that store `(value, receive time)`,
   ground truth sets the spawn pose on the first message, scan callback computes the
   clearance, safety callback logs only state changes, mission callback logs verbatim.
   A timer at `rate` writes one row (stale -> empty) and fsyncs about once a second.
   `close()` on shutdown.
5. **`square_pattern.py` + `square_drive.py`**: segments `[drive, turn] x 4 x laps`;
   the node waits for the sim clock, waits `start_delay`, looks up the command for
   `now - t_start` at 20 Hz, then publishes zero for `stop_hold`, logs SQUARE_DONE, exits.
6. **Analysis scripts**: argparse, read, compute, print and write markdown, optional
   matplotlib (Agg backend) plot.
7. **`config/metrics.yaml`**, **`launch/metrics.launch.py`** (args run_name, output_dir,
   use_sim_time, metrics_params), **setup.py** console_scripts, **package.xml** exec_depends
   (rclpy, geometry_msgs, nav_msgs, sensor_msgs, std_msgs, launch, launch_ros,
   ament_index_python, python3-matplotlib).
8. Build, pytest, then the smoke test of section 8 with fake publishers.

## 12. Status overlay and README GIFs

**`status_overlay`** (started by `metrics.launch.py`, so it runs in every task launch) puts
two lines of text above the robot in RViz, on `/viz/status` (MarkerArray, TEXT_VIEW_FACING):
the safety gate's state in its colour (green OK, orange WAIT_DYNAMIC / slow, red stops) and the
latest mission event for `event_seconds` (8 s). The wording is in `status_text.py` (no ROS,
tested in `test/test_status_text.py`); parameters in `config/metrics.yaml`, section
`status_overlay`. Decisions:
- It places the text with a TF lookup of the robot in the first of `frames` that exists (`map`,
  else `odom`), with no waiting, so it never blocks and needs no spin thread. (The tf2_ros spin
  thread raised an RCLError at shutdown in Humble.)
- An empty event line is sent as a DELETE of marker 1, not as blank text: RViz crashed with an
  Ogre "Vertex Buffer: Out of memory" on an empty TEXT_VIEW_FACING marker.
- Frequent events (`dynamic_release`, `goal_sent`, logger start/stop) are hidden, so the line
  shows what a viewer needs (waypoint reached/skipped, branch result, lane, hold reason).
- Known cosmetic issue: RViz renders spaces in text markers very wide.

**GIFs** (`scripts/gif/`, see its README): a launch is recorded headless on a hidden Xvfb
display inside the distrobox (`record.sh`), so nothing from the desktop is captured. ffmpeg on
the host grabs that display; `to_gif.sh` trims, speeds up, crops and captions. Two GIFs
(`odometry_drift`, `coverage_fill`) are drawn with matplotlib from recorded runs
(`data_gifs.py`), so they show measured data, not a re-simulation. RViz ignores "hide docks"
when a saved window state exists, so the GIFs are cropped to the 3D view instead.
