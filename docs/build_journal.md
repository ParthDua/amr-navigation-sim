# Build journal (chronological, append-only)

## Thu 26 Nov
- Installed ros-humble-ros-gz, robot_localization, py_trees_ros, twist_mux (Parth ran apt; sudo
  needs his password).
- Skeleton: 9 packages, colcon build OK (2d9ccae).
- Xacro + sensors + corridor world + bridge (eeb8446). Headless test found three problems: sensor
  frame names after fixed-joint lumping, ultrasonic floor hits, LaserScan conversion dropping rows.
  All fixed (see docs/design/01_robot_and_sensors.md).
- Parth confirmed GUI + teleop works.

## Mon 30 Nov
- Switched to build-first mode. Background subagents started for coverage maths, safety package
  and the three worlds.
- Phase 1: wheel_odometry (radius error +-0.5 %, slip 1 cm/sqrt(m), seed 42), ultrasonic_to_range,
  EKF (wheel vx, vy, vyaw + gyro vyaw). Found: bridge IMU covariance = 0 -> added imu_covariance.
  Found: maths tests importing node files need rclpy -> pure maths moved to *_math.py modules.

## 30 Nov — Mapping runs: two traps
- Launch-argument leak: nav.launch.py's new `params_file` argument replaced safety.launch.py's
  own `params_file` (launch configurations are global in Humble). safety_gate and scan_relay died,
  so there was no /scan and no map frame. Fixed by unique names (nav2_params, safety_params,
  metrics_params).
- Stopping a background `distrobox enter ... bash script.sh` from the host only killed the host
  wrapper. The script kept running inside the container, so three build_maps.sh loops ran at once,
  started simulators on the same ROS_DOMAIN_ID, and their `pkill` cleanup killed each other's
  runs. The symptoms looked like a Nav2 bug (TF "extrapolation into the past", goals never
  finishing). Fix: kill the in-container PIDs too (`ps -eo pid,cmd | grep build_maps`), and
  build_maps.sh now takes a flock so a second copy refuses to start.

## 30 Nov — Task A first runs
- Mapping rerun (single copy): rooms 10/10, branches 9/9, coverage 4/4 explore goals.
- task_a_run1: mission DONE in 209 s (A, B, C, Home reached; D unreachable, 3 attempts, skipped).
  Findings: (1) clearance 0.000 m in every row = LiDAR self-hit on the camera mast -> camera
  0.22 m; (2) demo reorder rejected (B already active) -> reorder [D, C, Home]; (3) mean waypoint
  error included the skipped D -> analysis now averages reached waypoints only; (4) shutdown
  tracebacks = rclpy ExternalShutdownException not caught -> caught in all nodes; (5) EKF yaw
  error grew 0.077 deg/s even at rest = gyro bias, not estimated by robot_localization -> gyro
  bias calibration at rest (first 200 samples) in imu_covariance.
- task_a_run2 (mast + reorder fixes, no gyro calibration yet): DONE in 203 s, reached-waypoint
  error mean 0.072 m (max 0.083 m), EKF final 0.172 m vs wheel 2.055 m over 35.1 m, AMCL final
  0.064 m. Two close passes (0.014 m, 0.039 m) when the moving box crossed behind the robot near
  room C: the box drives blind and Nav2 does not predict obstacle motion. Two real STOP_FRONT
  safety stops during Nav2 recoveries next to a wall while trying D.

## 30 Nov — Task B first run
- task_b_run1: DONE in 212.0 s, tree SUCCESS. B1 open_end (front 0.82, sides 1.14/1.02),
  B2 dead_end (0.84, 0.75/0.79), B3 skipped (Nav2 failed to the goal behind the blocker, well
  before the 60 s timeout), B4 open_end (0.80, 1.09/1.09). All match branch_expected.
  0 collisions, closest 0.136 m. EKF 0.069 m vs wheel 5.257 m over 44.6 m.
- After the run: dead_end_side_max 1.0 -> 0.9 m (B1's right side 1.02 m was only 2 cm above
  the old threshold; 0.9 is midway between the dead end's 0.79 and the rooms' 1.02).

## 30 Nov — Task C: four runs to a complete mission
- run1: corridor measured 1.999 m (true 2.0), 4 lanes. Lane change by NavigateToPose turned the
  robot to face the wall (0.48 m front overhang) -> stuck. Superseded.
- run2: lane change = spin / back up / spin. Every behaviour aborted "Collision Ahead": a costmap
  probe found a phantom lethal block 0.3-0.6 m right of the robot. Cause: Fortress depth point
  cloud is x-forward but was labelled camera_optical_frame (z-forward) -> points rotated 90 deg.
  Fix: depth sensor frame camera_link. Superseded.
- run3: spins/backups work; refusal at the outer lane (clearance 0.10 too tight for turning in
  place) and "face away from the lane" faced the wall when moving inwards. Fix: clearance 0.15,
  always face the middle (forward towards the middle, back up towards a wall). Superseded.
- run4: DONE in 145.7 s, 4 lanes, 3 detours around the obstacle. Coverage (all motion): floor
  65.58 %, reachable 86.21 %; overlap 57.8 / 59.0 % (counts lane-end turns as extra passes ->
  added a lanes-only view for later runs). 0 collisions, closest 0.046 m. EKF 0.091 m vs wheel
  0.689 m over 27.1 m. Several lane-change spins were still refused ("Collision Ahead");
  the lane follower recovered each time. To investigate.
- Probe at lane 0 (spin -1.57, backup 0.57, spin +1.57) with the local costmap captured at the
  refusal: no lethal cell under the footprint. Spin's collision check simulates
  simulate_ahead_time (2.0 s) of rotation, which near the end of the turn is past the target
  yaw -> front overhang in the wall. simulate_ahead_time 0.3 -> same probe succeeds.
- run5: robot 1 mm off the measured centre line faced the wall for lane 0 (facing rule used the
  robot's side). Fix: decide from the target lane. run6: DONE 164.3 s, all 4 lanes ok, reachable
  coverage 90.03 % (lanes only 79.72 %, overlap 25.51 %). 3 spins + 1 drive still refused at lane
  ends next to the outer wall (rear-corner swing vs 0.15 m clearance).
- scripts/coverage_png.py renders coverage.pgm. Note: requested overlap is 0.10; 4 lanes at 0.40 m
  give 0.20 of the width (docs said "asked 0.20" by mistake; corrected).

## 30 Nov: Phase 6 faults, re-runs, deliverables
- fault_demo.launch.py (+ faults.yaml, fault_driver). Ultrasonic run 1: STOP_FRONT/SLOW toggled
  14 times in 3 s (noise at the threshold) -> release_margin 0.05 m in the gate (+ tests).
  Final: STOP_FRONT at 0.24 m, front 0.264 m from the box. LiDAR: stop 0.45 s after the fault,
  recovery 0.05 s after scans return.
- Shutdown tracebacks (RCLError "context is not valid" after SIGINT): all node mains swallow
  exceptions only once rclpy is no longer ok.
- Re-runs after the depth-frame fix: task_a_run4 (203.0 s, mean 0.087 m), task_b_run2 (197.4 s,
  all outcomes as expected). Task A EKF 0.244 m traced to ~2 deg heading drift from the residual
  gyro bias of the 200-sample calibration (0.0024/sqrt(200) rad/s) on the final 7 m straight.
- README, docs/report.md, 00_architecture, review_plan, video_script (the last three drafted by
  forks, commands and numbers checked against the launch files and logs).
- Fresh clone (scratchpad): colcon build 9 packages, 194 tests pass; Task A headless from the
  clone: DONE 202.4 s, A/B/C/Home reached, D skipped (same as run4). The runner missed the end
  because `distrobox enter -- bash run_headless.sh ... '"event": "mission_done"'` lost the inner
  quotes; use the plain regex `mission_done` (README updated). Stopped by hand.

## 30 Nov: Task A moving obstacle, robot-side prediction
- Parth chose the robot-side fix (box stays blind) with a longer box track (x 9.6-12.9,
  half period 11 s). New: amr_safety/dynamic_obstacles.py (+ tests), dynamic_obstacle_monitor
  node, gate state WAIT_DYNAMIC (forward blocked, turning allowed), design doc 08.
- run7: monitor never held (TF lookups blocked in the single-threaded executor) ->
  TransformListener(spin_thread=True).
- run9: hold flickered all run in rooms without the box; median 117 of ~300 points
  "unexplained". Probes: at rest 0/303 unexplained; raw TF only 0.01 s behind the scan; but with
  the per-point 7x7 cell check, the node's TF buffer fell 1-7 s behind, so the "latest TF"
  fallback placed the scan with an old pose. -> precomputed clear mask, no fallback, tracks must
  travel >= 0.2 m and stay <= 1 m/s.
- run10: 1938 TF failures (TF for the scan stamp arrives a few ms after the scan, the 0.05 s
  wall-clock timeout did not catch it). Mission clean by luck, monitor blind. -> scan queue.
- metrics: WAIT_DYNAMIC episodes and time are reported separately from safety stops.
- run11: monitor works (11 TF failures, 0 unexplained points in the rooms, holds only at the
  box with vx -0.30). DONE 214.4 s, but 1 collision episode: hold ON at 176.5 s and OFF 0.1 s
  later because the "nose in the padded lane band" exception fired (2 cm inside the margin);
  the box hit the robot's side at 179.8 s. -> exception is now "would be hit standing still"
  (real radius, no margin) + HoldFilter release delay 0.5 s (+ the logged case as a test).
- GUI check (11:12-11:22, screen unlocked; screenshots in the scratchpad, not committed): Task B
  (mission_done), Task C (4 lane_done, 1 refused lane-change step as in the headless runs),
  LiDAR fault (STOP 0.45 s after the dropout, OK 0.05 s after scans return) and ultrasonic
  fault (SLOW 0.46 m, STOP_FRONT 0.25 m; RViz shows the front cones short while the LiDAR shows
  nothing ahead) all look right in RViz. Observation: the global costmap shows scattered
  single marked cells on free floor (most visible in Task C); missions are not affected.
- Costmap speckles: A/B Task C run with/without the global range layer. With it, lethal cells on
  open floor grow to 214 (band 0.2-0.4 m from the side walls); without, ~0. No mission effect
  (4/4 lanes, 90.4 vs 90.7 % reachable coverage, lane-end refusals in both). Documented in 03 and
  README; configuration unchanged.
