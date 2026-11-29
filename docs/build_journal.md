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
