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
