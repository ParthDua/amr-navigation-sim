# Task 1 report: AMR navigation in simulation

Gazebo Fortress + ROS 2 Humble, diff-drive robot 0.60 x 0.50 m. Every number below comes from a
headless run in `results/<run>/` (trajectory.csv, events.csv, launch.log), analysed with
`amr_evaluation` (`analyze_mission`, `analyze_odometry`, `aggregate_runs`) and the coverage
tracker. Three runs per task. Runs that were superseded by a fix are kept in
`results/_superseded/` with the reason.

## Setup in one paragraph
Noisy sensors: 2D LiDAR (1 cm noise), 4 ultrasonics at 8 cm height, a depth camera, an IMU with
bias, and my own wheel odometry with ±0.5 % wheel-radius error and random slip. Gazebo's perfect
odometry and TF are not used. robot_localization's EKF fuses the wheel speed and the IMU yaw rate
(gyro bias averaged at start-up). Maps were built with slam_toolbox while Nav2 followed an
automatic explore route; task runs use map_server + AMCL. The costmaps use the LiDAR, the
ultrasonics (range layer) and the depth camera (voxel layer, local costmap). A separate safety
gate sits between Nav2's `/cmd_vel` and the robot.

## Results (3 headless runs per task; mean ± sample std, min–max in `results/summary_task_*.md`)

| | Task A: waypoints | Task B: branches | Task C: coverage |
|---|---|---|---|
| Runs | task_a_run19–21 | task_b_run2–4 | task_c_run6–8 |
| Outcome (every run) | DONE: A, B, C, Home reached; D skipped | DONE: all 4 branch outcomes as expected | DONE: 4/4 lanes |
| Mission time | 226.8 ± 26.6 s | 198.9 ± 2.4 s | 151.8 ± 13.0 s |
| Path length (ground truth) | 38.0 m | 45.1 m | 27.9 m |
| Waypoint error (reached) | mean 0.066 ± 0.012 m, max 0.136 m | – | – |
| Closest approach (LiDAR to footprint) | 0.028 m (min 0.000) | 0.122 m (min 0.084) | 0.055 m (min 0.046) |
| Near-misses (< 0.10 m) / collisions (< 0.02 m), total over 3 runs | 7 / **2** (runs 19, 21: the moving box) | 1 / 0 | 12 / 0 |
| Safety-gate stops per run | 2, 1, 1 | 1 | 0 |
| Waits for the moving box (WAIT_DYNAMIC or WAIT_BACKOFF) | 12, 2, 11 (17.4 s on average) | – | – |
| Final error: wheel odom / EKF / AMCL | 3.65 / 0.141 / 0.071 m | 5.71 / 0.216 / 0.086 m | 0.77 / 0.144 / 0.212 m |
| Final heading error: wheel / EKF | 42.9° / 1.0° | 47.3° / 2.0° | 14.9° / 1.6° |

**Task A details.** Waypoint D is added at run time (service `/waypoints/add`) on purpose
behind a wall. The queue is then reordered to [D, C, Home]. Nav2 aborts D three times and the
manager skips it (policy `skip` after `max_retries`), as intended.

A box drives blind (it ignores the robot) back and forth across the route to room C. Nav2
treats it as static, so the robot itself predicts it. LiDAR points that the saved map does not
explain are clustered and tracked, and their velocity is estimated. If driving on would bring
the footprint into the box's predicted path within 5 s, forward motion is held. If the box
would reach the robot even standing still, the robot picks the choice with the most predicted
clearance: back off slowly (gate state WAIT_BACKOFF), or drive on if it is already in the
box's lane (`dynamic_obstacle_monitor`, design doc 08).

**Task A is not solved yet: 2 collision episodes in 3 runs.** Before the prediction (runs 4–6,
shorter box track) there were 0, 1 and 6 collision episodes; run 6 took 441 s with 41 gate
stops. With the final rules (runs 19–21) there were 1, 0 and 1. The robot now waits longer
(17 s on average), so the mission takes 227 s instead of ~200 s. In both remaining contacts the
box reached a robot that was **backing off**:
- In run 19 the box reversed at the end of its track 2 s after the robot had started to cross
  (a constant-velocity prediction cannot foresee that).
- In run 21 the box came end-on. When the LiDAR sees its leading face, the centroid is on the
  box's centre line, so the 0.20 m standing-still disc underestimated its reach. The robot
  reversed 0.42 m at 0.15 m/s and was 0.5 cm short.

An earlier rule gave 0 collisions in three runs (12–14), but only by timing: the same rule
failed in two GIF recordings and in run 15. Every superseded run and its reason is in
`results/_superseded/README.md`.

**Task B details.** The behaviour tree (py_trees) visits each branch: B1 open end, B2 dead end,
B3 blocked by a box (Nav2 fails, the branch is logged and skipped), B4 open end, then Home.
Classification uses the LiDAR at the branch end (front / left / right distances).

**Task C details.** The width is measured from the LiDAR: 1.999 m (world 2.0 m). With clearance
c = 0.15 m, robot width w = 0.50 m and requested overlap o = 0.10: usable width U = W − 2c − w =
1.2 m, maximum spacing w(1 − o) = 0.45 m, lanes n = ceil(U / 0.45) + 1 = 4, spacing U/(n − 1) =
0.40 m (real overlap 0.20 of the width; rounding up never leaves a gap). The box on the lanes is
detected from the LiDAR; the robot detours through the corridor middle and rejoins the lane
(3 detours).

Coverage, task_c_run6 (the 3-run means are 88.8 ± 1.4 %, 78.1 ± 2.7 % and 68.6 ± 1.6 %):

| Coverage (5 cm grid, ground-truth pose, 0.50 m cleaning width) | Covered | Overlap (cells covered 2+ times / covered) |
|---|---|---|
| Reachable floor (cells a lane can reach), all motion | **90.0 %** | 54.7 % |
| Reachable floor, lane-following only | 79.7 % | 25.5 % (lane geometry alone: 17.6 %) |
| All free floor incl. the 0.15 m wall strips, all motion | 70.0 % | 53.5 % |

"All motion" also counts turns, lane changes and detours; they pass over cleaned floor, which is
why that overlap is high. Coverage image: `results/task_c_run6/coverage.png`.

**EKF vs raw odometry.** Over all nine runs the EKF's final error is on average 5–26 times
smaller than the wheel odometry's (task means 0.14–0.22 m against 0.77–5.71 m). Its heading
error stays at about 1–2°, against 15–47° for the wheels: the gyro fixes the heading, which is
what makes wheel odometry drift. A separate 0.8 m square test (two laps) gave 0.016 m (EKF)
against 0.098 m (wheel).

**Faults** (`fault_demo.launch.py`, no planner: a "blind" driver keeps commanding forward).

| Fault | Detection | Reaction | Recovery |
|---|---|---|---|
| Low box (0.12 m) under the LiDAR plane, 0.3 m/s | front ultrasonics: SLOW at 0.47 m, STOP_FRONT at 0.24 m | stopped 0.264 m from the box (ground truth) | when the command stops |
| LiDAR dropout, 5 s, at 0.2 m/s | 0.45 s after the fault (`/scan` older than 0.5 s) | full stop (STOP_LIDAR_DROPOUT) | automatic, 0.05 s after scans returned |

## Failure analysis (what went wrong and what I changed)
1. **Depth cloud in the wrong frame.** Fortress publishes the cloud x-forward, but it was labelled
   with the optical (z-forward) frame. The floor appeared as a lethal block beside the robot, and
   Nav2's spin/backup refused to move. Fix: frame `camera_link`. Found by dumping the costmap.
2. **LiDAR saw its own camera mast.** Clearance was 0 in every row of the first Task A run. Fix:
   camera mounted at 0.22 m, below the scan plane (0.25 m).
3. **Gyro bias.** The EKF drifted 0.077°/s at rest; robot_localization does not estimate bias.
   Fix: average 200 IMU samples at start. The remaining bias (≈ 0.0024/√200 rad/s) still gives
   ~2° heading drift in 3 min. In Task A run4 that grows into 0.24 m on the last 7 m straight;
   AMCL corrects it in the map frame (0.061 m). Fix for later: more samples.
4. **Coverage lane changes.** A diff-drive robot cannot move sideways, and the front overhang
   (0.48 m) cannot face a nearby wall. NavigateToPose turned it to the wall. My manoeuvre: spin
   to face the corridor middle, drive or back up the lateral distance, spin to the lane heading.
   Two bugs on the way: Nav2's Spin collision check looked 2 s ahead, past its target heading,
   into the wall (fix: 0.3 s); and "face the middle" decided from the robot's side faced the wall
   when the robot stood 1 mm off centre (fix: decide from the target lane).
5. **Still not solved.** In Task C, 3 spins and 1 drive at lane ends next to the outer wall were
   refused ("Collision Ahead"). At 0.15 m clearance the axle is ~0.40 m from the wall and the
   padded rear corner swings out 0.30 m, so a few cm of lane error is enough. The lane follower
   recovered every time. A clearance of ~0.20 m would avoid it but leave wider strips uncleaned.
6. **Safety-gate flicker.** With ~1 cm ultrasonic noise at the 0.25 m threshold, the gate
   switched STOP/SLOW 14 times in 3 s. Fix: release the stop only above 0.30 m (hysteresis).
7. **Moving box.** Before the prediction, the closest approach and all gate stops were where
   the robot crossed the blind box's track; one run had 6 collision episodes. The monitor then
   went through 5 development runs. TF lookups were blocked in a single-threaded node. A
   "latest TF" fallback misplaced the walls, so they looked like obstacles. Per-point map checks
   in Python starved the TF thread. Finally, an "already in the lane" exception released the
   hold 2 cm into the safety margin, and the box hit the robot's side, where no ultrasonic
   looks. After that, the rule for "the box would hit me even if I stopped" went through four
   more versions, each found by a measured run:
   - "drive on" drove head-on into a box that was about to graze the nose (run 15);
   - "hold" let the box graze the nose of a robot that Nav2 itself had parked at the lane edge
     (run 17);
   - "back off" chattered at the decision boundary (run 18);
   - with a release delay, the back-off is still too slow or too short in 2 of 3 runs
     (runs 19, 21; see Task A details).

   Each fix is in design doc 08.
8. **Near-misses in Task C** (0.046 m in run 6) were on lane 0 next to the wall after a detour
   and at the following lane-end turn. No episode came under the 0.02 m collision threshold.

## Next steps (to do)
1. **Moving box (Task A).** Use the full obstacle radius (0.30 m) in the standing-still check,
   so the robot backs off earlier, and raise the back-off speed to 0.25 m/s. Then run 3 more
   measured runs. Longer term: track the box as a box (orientation and extent), not a disc
   around a centroid, and give the planner the predicted cells (a costmap layer) so it does not
   stop the robot at the lane edge in the first place.
2. Task C: a lane clearance of about 0.20 m against the refused lane-end spins.
3. More runs per task (10+) for meaningful statistics.

## Limitations
Three runs per task (a small sample; the box timing differs from run to run). Task A still
has collision episodes with the moving box (2 in 3 runs, see above). The moving-obstacle prediction assumes constant velocity and a straight-driving robot.
Ultrasonics miss obstacles lower than 8 cm. The IMU orientation
from Gazebo is noise-free, so only the gyro rate is fused. The Docker image is tested headless only
(build, tests, Task A). Everything runs in simulation; a real robot needs a hardware e-stop beside the
software gate.
