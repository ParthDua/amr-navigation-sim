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
| 30 Nov | Build first, review later; subagents for sim-free code | Time; Parth's instruction |
| 30 Nov | cmd_vel chain: /cmd_vel -> safety_gate -> /cmd_vel_safe -> Gazebo | Gate independent of the planner and of teleop |
| 30 Nov | LiDAR dropout injected by scan_relay (/scan_raw -> /scan) | Reproducible fault without killing the bridge |
