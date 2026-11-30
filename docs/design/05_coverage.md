# 05 Task C: corridor coverage (custom boustrophedon planner + tracker)

The lane formula and its derivation are in [05a_coverage_math.md](05a_coverage_math.md). This
file covers everything around it: measuring the corridor, driving the lanes, changing lanes,
going round the obstacle, and measuring coverage and overlap.

## Concept in simple steps
1. **Measure, don't assume.** The robot stands still at the start (1.0, 0.0), facing along the
   corridor. From 20 LiDAR scans it takes the left wall, right wall and end wall distances
   (median over rays and scans). Width W = left + right. Corridor axis = robot heading.
2. **Plan the lanes.** `compute_lanes(W, w=0.5, o=0.10, c=0.15)` (Parth's formula, see 05a) gives
   n lanes and their offsets from the left wall. `boustrophedon_waypoints` turns them into lane
   start and end points, alternating direction. `corridor_to_world` puts them in the map frame.
3. **Change lanes like a diff-drive robot.** It cannot move sideways. So, between lanes:
   spin to face the corridor middle, drive forward (if the next lane is towards the middle) or
   back up (if it is towards a wall) by the lateral distance, then spin to the lane heading
   (`coverage_path.transition_steps`, using Nav2's /spin, /drive_on_heading, /backup).
4. **Follow our own straight lane line.** The lane is sent as a `nav_msgs/Path` to Nav2's
   `FollowPath` (controller only). The global planner is not used on a lane, because it would
   pull the path to the low-cost corridor middle.
5. **Go round the obstacle and come back.** While following, the planner checks the LiDAR for
   at least 3 points on the lane, 0 to 0.6 m ahead of the front face. If found: cancel the lane,
   `NavigateToPose` to the corridor middle 1.0 m past the obstacle (Nav2 plans round it; the
   middle is always reachable), do the lane-change manoeuvre back onto the lane there, and
   follow the rest of the lane.
6. **Measure coverage on a grid.** `coverage_tracker` marks a 5 cm grid with the cleaning
   footprint (0.5 x 0.4 m under the chassis) at every ground-truth pose. Each cell remembers the
   set of segment ids that covered it. At `mission_done` it writes `coverage.json` and
   `coverage.pgm`.

## Decisions and why
| Decision | Why | Rejected |
|---|---|---|
| Measure W and the lane length from the LiDAR at the start | The brief wants the planner to adapt to the corridor; nothing about the geometry is in the YAML | Width as a parameter (would hide the measurement step) |
| Perpendicular distance `r * |sin(a)|` over +-10 deg sectors, median of medians | Rays a few degrees off 90 deg still measure the wall right; the median rejects noise (1 cm LiDAR noise) | One ray at exactly +-90 deg (noisy, may hit a gap) |
| Corridor frame origin on the LEFT wall, level with the robot | Lane offsets d_i are measured from the left wall (05a), so the plan maps directly | Origin on the centre line (signs flip per side, easier to get wrong) |
| Lane length = front distance + lidar_x - end_margin (1.2 m) | The robot needs room at the lane end to spin (0.48 m front overhang) | Driving to the wall (no room to turn) |
| Lane change = spin / forward-or-backup / spin, always **facing the corridor middle** | Front overhang 0.48 m, rear only 0.12 m: facing a nearby wall is never possible; backing towards a wall needs only the short rear | NavigateToPose to the next lane start (faced the wall, task_c_run1); "face away from the next lane" (faced the wall when moving inwards, task_c_run3) |
| Clearance c = 0.15 m (not 0.10) | Turning in place on an outer lane needs the axle >= ~0.40 m from the wall (rear corners 0.30 m incl. padding + one costmap cell) | 0.10 m (final spin refused, task_c_run3) |
| Outer lanes: move 0.03 m less (`outer_lane_shortfall`) | Keeps the rear outside the safety gate's 0.25 m rear stop distance; the lane follower corrects the few cm | Exact distance (gate stops the backup) |
| FollowPath on our straight line | Coverage needs the robot ON the lane; NavFn would bend the path to the middle | NavigateToPose per lane end (path not on the lane) |
| Detour target on the corridor MIDDLE past the obstacle, then lane change back | An outer lane point may be next to a wall where the robot cannot arrive sideways; the middle is always reachable | Lane point just behind the obstacle (failed in task_c_run2) |
| A lane-change step that fails is logged (`lane_change_step_failed`) and the mission goes on | FollowPath still brings the robot onto the lane; one refused spin should not end the mission | Abort the mission |
| Segment ids on `/coverage/segment`: lane i -> i, change to lane i -> 1000 + i, detour k -> 2000 + k | The tracker can count distinct passes and separate lanes from transitions | Counting raw pose samples (a robot standing still would look "overlapped") |
| Ground truth for the coverage trace | Coverage is an evaluation number; using the estimate would mix localisation error into it | AMCL pose (stated: the robot's own estimate is used for driving only) |
| Unknown map cells are not floor | The inside of the obstacle is never seen by the LiDAR (unknown), so it is not cleanable floor | Counting unknown as free (lowered coverage, wrong) |

## Files and parameters
- `src/amr_missions/amr_missions/coverage_math.py`: `compute_lanes`, `boustrophedon_waypoints`,
  `corridor_to_world`, `coverage_stats` (05a). Tests: `test/test_coverage_math.py` (16 tests).
- `src/amr_missions/amr_missions/coverage_path.py`: `transition_steps(robot_xy, lane_start_xy,
  lane_heading, middle_xy, shortfall, min_shift)` -> list of `('spin', yaw)`, `('forward', d)`,
  `('backup', d)`. Tests: `test/test_coverage_path.py` (6 tests: centre -> outer lane backs up,
  outer -> inner drives forward facing the middle, shortfall, along-lane offset ignored, tiny
  shift only turns).
- `src/amr_missions/amr_missions/coverage_planner.py`: the node. States WAIT_NAV2 -> MEASURE ->
  GOTO_START (lane-change steps) -> FOLLOW -> (DETOUR_PENDING -> DETOUR -> lane change) -> DONE.
  Action clients: `navigate_to_pose`, `follow_path`, `spin`, `backup`, `drive_on_heading`.
  Publishes `/coverage/plan` (latched JSON), `/coverage/segment` (Int32), `/coverage/lane_path`
  (Path, for RViz), `/mission/events` (JSON: mission_start, coverage_plan, lane_change,
  lane_change_step_failed, lane_follow, obstacle_on_lane, detour, resume_lane, lane_done,
  mission_done).
- `src/amr_missions/amr_missions/coverage_tracker.py`: grid, footprint trace, stats.
  Publishes `/coverage/stats` (1 Hz). Writes `results/<run>/coverage.json` and `coverage.pgm`
  (black = obstacle/outside, dark grey = never covered, light grey = once, white = 2+ segments).
- `src/amr_missions/config/task_c.yaml`:
  - coverage_planner: `robot_width 0.5`, `overlap 0.10`, `clearance 0.15`, `lidar_x 0.25`,
    `robot_front 0.48`, `end_margin 1.2`, `measure_scans 20`, `side_sector 0.17`,
    `front_sector 0.05`, `path_step 0.05`, `detect_distance 0.6`, `detect_half_width 0.30`,
    `obstacle_clear 1.0`, `detour_step 0.5`, `backup_speed 0.15`, `outer_lane_shortfall 0.03`.
  - coverage_tracker: `cell_size 0.05`, `clean_width 0.5`, `clean_length 0.4`,
    `clean_offset_x 0.18`, `output_dir results`, `run_name task_c`.
- `src/amr_bringup/launch/task_c_coverage.launch.py`: nav.launch (coverage.sdf, AMCL on
  maps/coverage.yaml, spawn (1.0, 0.0, 0.0)), coverage_planner, coverage_tracker, metrics.launch.
  Args: `headless`, `rviz`, `run_name`, `overlap` (0.10), `clearance` (0.15).
- `src/amr_navigation/params/nav2.yaml`, behavior_server: `simulate_ahead_time: 0.3` (see
  "What went wrong", last items).
- World `coverage.sdf`: corridor x 0..8 m, walls at y = +-1.0 (2.0 m wide), one
  0.4 x 0.4 x 0.5 m obstacle at (4.0, 0.25) (02_worlds.md).

## The coverage numbers: two regions x two pass definitions
The tracker reports four views. They answer different questions; all four are honest.

**Region (the denominator):**
- **floor**: every free cell of the measured corridor rectangle (wall to wall, from 1 m behind
  the start to the end wall). Includes the c = 0.15 m strips along the walls and the space
  behind the start and past the lane ends, which a 0.5 m wide footprint on the planned lanes can
  never reach. "How much of the whole corridor floor got cleaned."
- **reachable**: free cells at least c from each wall and between the lane start (x = 0) and
  the lane end (x = lane length). "How much of the area the plan is meant to clean got cleaned."
  This is the number that judges the planner.

**Passes (what counts as cleaning):**
- **all motion**: every segment cleans (lanes, lane changes, detours). Spinning at a lane end
  sweeps cells of the lane just driven again, so this overlap is high.
- **lanes only**: only the planned lanes (segment id < 1000) count. This overlap is the one to
  compare with the planned lane overlap `o_act = 1 - s/w`.

**Formulas** (per region, 05a): coverage % = cells with >= 1 pass / region cells;
overlap % = cells with >= 2 distinct passes / cells with >= 1 pass.

## How to run and test
```bash
# headless, inside the distrobox from the repo root (results/task_c_runN/...)
bash scripts/run_headless.sh task_c_coverage.launch.py task_c_run5 'mission_done' 1500
# with Gazebo GUI + RViz (lane path on /coverage/lane_path)
ros2 launch amr_bringup task_c_coverage.launch.py
# another overlap / clearance
ros2 launch amr_bringup task_c_coverage.launch.py overlap:=0.25 clearance:=0.20
# results
cat results/task_c_run5/coverage.json
ros2 run amr_evaluation analyze_mission results/task_c_run5
ros2 run amr_evaluation analyze_odometry results/task_c_run5
# unit tests (no ROS needed)
python3 -m pytest src/amr_missions/test/test_coverage_math.py src/amr_missions/test/test_coverage_path.py -q
```
Check in the log: `EVENT {"event": "coverage_plan", ...}` (measured width ~2.0 m, n_lanes 4),
one `lane_follow` and `lane_done` per lane, `obstacle_on_lane` / `detour` / `resume_lane` near
x = 4, then `mission_done` and the `COVERAGE {...}` line.

## Measured results
From `results/task_c_run6` (one run, 30 Nov; `coverage.json`, `mission_summary.md`,
`odometry_summary.md`, `coverage.png` made with `scripts/coverage_png.py`):

| Metric | Value |
|---|---|
| Measured corridor width (from /scan) | 1.999 m (world: 2.0 m) |
| Lanes / spacing / actual overlap | 4 lanes, 0.400 m apart; overlap 0.20 of the robot width (asked 0.10; the lane count is rounded up) |
| Mission time | 164.3 s, outcome DONE, all 4 lanes `ok` |
| Detours around the box | 3 (lanes 0, 1, 2; lane 3 passes beside it) |
| Coverage of reachable floor, all motion | 90.03 %, overlap 54.66 % |
| Coverage of reachable floor, lanes only | 79.72 %, overlap 25.51 % |
| Coverage of all free floor (incl. wall margins), all motion | 69.96 %, overlap 53.51 % |
| Closest approach (LiDAR to footprint) | 0.046 m; 4 near-miss episodes (< 0.10 m), 0 collisions |
| Safety stops | 0 |
| Odometry over 27.8 m | wheel 1.742 m / 24.1 deg, EKF 0.094 m / 0.7 deg, AMCL 0.178 m |

Still imperfect: 3 lane-change spins and 1 drive were refused ("Collision Ahead"), all at
lane ends near the outer wall; the lane follower (FollowPath) recovered every time. Reason:
at clearance 0.15 m the axle is ~0.40 m from the wall and the padded rear corner swings out to
0.30 m, so a few cm of lane-following error puts the corner into the wall's lethal band.
Raising clearance to ~0.20 m would fix it at the cost of a wider uncleaned strip at each wall.
The "all motion" overlap is high because detours and lane changes pass over cleaned floor; the
lanes-only overlap (25.5 %) is the one to compare with the lane geometry: 4 lanes of 0.50 m
at 0.40 m spacing overlap in 3 bands of 0.10 m, i.e. 0.3 / 1.7 = 17.6 % of the covered area.
The extra comes from lane-following wobble and lane re-starts after detours.

## What went wrong (and the fix)
- task_c_run5: the robot started 1 mm off the measured centre line, so "face the middle as seen
  from the robot" faced the wall and tried to drive forward into it. Fix: the facing side is
  decided from the TARGET lane (`coverage_path.py`, tests `test_robot_just_off_centre_...` and
  `test_target_on_centre_line_uses_robot_side`).
Runs task_c_run1 to run5 are kept in `results/_superseded/` with a README.
1. **Lane change by NavigateToPose faced the wall** (task_c_run1). To reach lane 0 (0.35 m from
   the wall) sideways from the centre line, Nav2 turned the robot to face the wall; the 0.48 m
   front overhang cannot fit, the front ultrasonics stopped it (STOP_FRONT) and the goal failed
   after 165 s of recoveries. Fix: the spin / backup / spin manoeuvre (`coverage_path.py`).
2. **Every behaviour aborted with "Collision Ahead"** (task_c_run2). A probe dumped the local
   costmap: a phantom lethal block 0.3-0.6 m to the robot's right. Cause: Fortress publishes the
   depth point cloud x-forward / z-up, but it was labelled with the optical frame, so the voxel
   layer rotated the floor and walls into the wrong place. Fix: `<ignition_frame_id>camera_link`
   on the depth sensor (01_robot_and_sensors.md, problem 9).
3. **Final spin at the outer lane refused, and the robot faced the wall moving inwards**
   (task_c_run3). With c = 0.10 the axle was 0.38 m from the wall and the rear corners came
   within one costmap cell of it; "face away from the next lane" pointed the front at the wall
   when the next lane was towards the middle. Fix: c = 0.15 and the face-the-middle rule (drive
   forward towards the middle, back up towards a wall).
4. **Some final spins still refused ("Collision Ahead")** (task_c_run4; the lane follower
   recovered each time). A probe repeated the lane-0 change (spin -1.57, back up 0.57, spin
   +1.57) and kept the costmap from the moment of refusal: **no lethal cell under the footprint**
   (nearest lethal cells 0.2 m behind the rear edge). The Spin behaviour's collision check
   simulates ahead for `simulate_ahead_time` (2.0 s) at the current turn rate. Near the end of a
   90 deg turn this looks ~1.4 rad past the current yaw, i.e. well beyond the target yaw, where
   the 0.48 m front overhang would be in the wall. (DriveOnHeading's header in
   /opt/ros/humble/include/nav2_behaviors shows its check stops at the remaining distance;
   spin.cpp is not installed, so the Spin side is inferred from the behaviour, then proven.)
   Fix: `simulate_ahead_time: 0.3` in nav2.yaml (<= 0.3 rad at 1 rad/s; BackUp/DriveOnHeading at
   0.15 m/s look 4.5 cm ahead, and the safety gate still stops on the ultrasonics). Verified: the
   same probe with 0.3 s -> spin succeeded.
5. **Obstacle interior counted as uncovered floor.** The inside of the box is unknown in the
   map (the LiDAR never sees it) and was counted as free. Fix: unknown cells are not floor.
6. **Overlap inflated by lane changes and detours.** Spinning at lane ends and the detour path
   re-sweep cells, so "all motion" overlap (~58 % in task_c_run4) says little about the lane
   plan. Fix: the extra "lanes only" view (segment id < 1000).

## Honest limitations
- The cleaning footprint is a modelled 0.5 x 0.4 m rectangle under the chassis; there is no
  real brush. Coverage is traced from ground truth (evaluation only).
- The corridor must be straight and the robot must start facing along it; the measurement uses
  one standing pose.
- The c = 0.15 m strips along the walls are never cleaned by design (the robot cannot turn
  there); "floor" coverage shows this cost.
- Around the obstacle, the detour path cleans what Nav2's path happens to cover; the lane next
  to the obstacle has a gap of about `obstacle_clear` behind it.
- A refused lane-change step is skipped, not retried; FollowPath then corrects the pose.

## Rebuild from scratch
1. `coverage_math.py` + tests (05a).
2. `coverage_path.transition_steps` + tests: lateral offset d along the lane's left normal,
   offset m to the middle, face the middle, forward if d and m have the same sign else backup.
3. coverage_planner: wait for bt_navigator active and all 5 action servers; collect 20 scans;
   measure; plan; publish `/coverage/plan`; per lane run the steps, then FollowPath on a 5 cm
   straight Path; LiDAR check for points on the lane ahead; detour via NavigateToPose to the
   middle; lane change back; mission_done.
4. coverage_tracker: grid from `/coverage/plan` and `/map`; mark the footprint from
   `/ground_truth/odom` with the segment id; stats in four views; JSON + PGM at mission_done.
5. task_c.yaml and task_c_coverage.launch.py; set behavior_server `simulate_ahead_time: 0.3`.
6. Run headless, read coverage.json, look at coverage.pgm.

## Interview questions and live-change ideas
- Why does the robot back up towards a wall but drive forward towards the middle? (0.12 m rear
  vs 0.48 m front overhang.)
- Why is reachable coverage higher than floor coverage, and which one judges the planner?
- Why count distinct segment ids per cell and not pose samples?
- What would change for a corridor that is not straight? (Measure per section, or use the map:
  cell decomposition.)
- What does `simulate_ahead_time` trade off? (Earlier collision warning vs false refusals at the
  end of a turn near a wall.)
- Why FollowPath and not NavigateToPose on the lanes?
- Live change: `overlap:=0.25` (more lanes? check with the formula: W 2.0, c 0.15, w 0.5 ->
  U 1.2, s_max 0.375, n = ceil(3.2) + 1 = 5); `clearance:=0.20` (n = ceil(1.1/0.45) + 1 = 4).
