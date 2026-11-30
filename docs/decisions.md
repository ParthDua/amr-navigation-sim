# Decision log

| Date | Decision | Why |
|---|---|---|
| 25 Nov | ROS 2 Humble + Gazebo Fortress (ros_gz) in the `humble` distrobox | Brief asks for gz sim; Humble + Nav2 already known; Fortress is Humble's paired Gazebo |
| 25 Nov | Python (rclpy) for own nodes | Faster to write and explain; no performance need for C++ |
| 26 Nov | Chassis 0.60 x 0.50 m, wheel r 0.08, separation 0.46, caster mu 0 | "Wide" cleaner-like body; fits 1.2 m doors; caster must slide |
| 26 Nov | LiDAR 0.25 m, ultrasonics 0.08 m, camera 0.30 m pitched 0.25 rad | A 0.12 m box sits under the LiDAR plane: shows why ultrasonics/depth exist |
| 26 Nov | All dimensions and noise in robot.yaml, read by Xacro | No magic numbers; one place to change for a live demo |
| 26 Nov | Ultrasonic = 5x3 gpu_lidar fan, vertical cone 0..+15 deg | Fortress has no sonar; downward rays hit the floor |
| 26 Nov | Bridge ultrasonic point clouds, not LaserScan | LaserScan conversion keeps only one row of rays |
| 26 Nov | DiffDrive odometry/TF only temporary | It is perfect; brief requires noisy wheel odometry + EKF |
| 30 Nov | Build first, review later; subagents for sim-free code | Time (deadline); my call |
| 30 Nov | cmd_vel chain: /cmd_vel -> safety_gate -> /cmd_vel_safe -> Gazebo | Gate independent of the planner and of teleop |
| 30 Nov | LiDAR dropout injected by scan_relay (/scan_raw -> /scan) | Reproducible fault without killing the bridge |

## 30 Nov — Mapping uses a fixed-size global costmap
- During SLAM mapping the global costmap is a fixed 30 x 20 m window with only live sensor layers
  (params/nav2_mapping_overrides.yaml, merged on top of nav2.yaml by mapping.launch.py).
- Why: with a static layer, the global costmap only covers the map built so far, so goals in rooms
  not yet seen were rejected ("goal off the global costmap"). Normal task runs still use the
  static layer on the saved map.
- Rejected: many intermediate "visibility" goals (fragile, needed per-world tuning).

## 30 Nov — Unique launch-argument names per package
- safety.launch.py takes `safety_params`, metrics.launch.py `metrics_params`, nav.launch.py
  `nav2_params` (it passes this on to Nav2's own `params_file`).
- Why: in ROS 2 Humble, launch configurations set by an included launch file are global, not
  scoped. A `params_file` argument meant for Nav2 replaced the safety YAML, and safety_gate and
  scan_relay died on start (seen in a mapping run: no /scan, so no map frame).

## 30 Nov — Speckle filter on saved maps
- scripts/save_map.py sets an occupied pixel to free when all 8 neighbours are free (6, 6 and 5
  pixels in rooms, branches, coverage). Automatic and in the script, not a hand edit.
- Why: single spurious LiDAR hits in open floor become 0.45 m inflated keep-out blobs in the
  static costmap, which would push coverage lanes and paths around nothing.

## 30 Nov — Task A moving box stays blind; the robot predicts it (dynamic_obstacle_monitor)
- The robot holds forward motion (gate state WAIT_DYNAMIC, turning allowed) while a LiDAR-tracked
  moving object is predicted to touch its footprint within 5 s if it drove on. No hold if the
  robot is already inside the object's lane (it must clear the lane, not stop in it).
- The box track is longer (x 9.6-12.9, half period 11 s) so real gaps exist at door C; the box
  still ignores the robot.
- Why: in runs 4-6 only the ultrasonic stop prevented contact (closest 0.045 m). Making the box
  yield was rejected (my call): it would change the test, not the robot.
- Rejected: a predicted-obstacle costmap layer (C++ plugin, too much for the time left).
- Design doc: docs/design/08_dynamic_obstacles.md.

## 30 Nov — Monitor processes a scan only with TF at the scan's own stamp
- Scans are queued until TF for their stamp exists; no fallback to the latest TF. The map
  check is a precomputed mask.
- Why: the fallback misplaced the walls by up to ~1 m while driving (run 9: hold flicker all
  run), and the per-point cell check starved the TF listener thread (probe: buffer 1-7 s behind).
