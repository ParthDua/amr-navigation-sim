# Video script (3-5 min)

## Setup before recording
- Screen: Gazebo GUI on the left, RViz on the right, one terminal at the bottom.
- Every command runs inside the distrobox from the repo root, after `colcon build`:
  ```bash
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ```
- Only one Gazebo at a time. Stop each launch with Ctrl-C, then `pkill -f "ign gazebo"`.
- The task launches default to GUI + RViz (`headless:=false rviz:=true`). Give each recording its
  own `run_name` so it does not overwrite the measured runs in `results/`.
- Gazebo runs in real time, so a full mission takes about 3 minutes. Record the full runs, then
  speed up the boring parts (show "x4" on screen) or cut them.
- Fill the `<from report>` slots from docs/report.md. Never say a number that is not in the
  report.

## 0:00-0:30 Intro and architecture (30 s)
- Show: the README architecture diagram (docs/design/00_architecture.md).
- Say: "This is a differential-drive robot in Gazebo Fortress with ROS 2 Humble. It has a LiDAR,
  a depth camera, four ultrasonics, an IMU and noisy wheel odometry. An EKF fuses the wheel
  odometry and the gyro. AMCL localises on maps I built with slam_toolbox. Nav2 drives. Every
  velocity command passes an independent safety gate before it reaches the robot."

## 0:30-1:30 Task A: multi-waypoint navigation (60 s)
```bash
ros2 launch amr_bringup task_a_waypoints.launch.py run_name:=video_task_a
```
- Show: RViz with the map, the path, the costmaps and waypoints A, B, C, Home. Then the robot
  driving.
- Point out:
  - The moving box in Gazebo crosses the route to room C. It is blind: it does not react to
    the robot. Near door C, the robot sees it move with the LiDAR and waits before its predicted
    path. Show the terminal line `dynamic hold ON: track ... moving (0.25, ...) m/s` and the
    gate state WAIT_DYNAMIC (`ros2 topic echo /safety/status`). The robot drives on once the box
    has passed. (Some runs need no wait: it depends on where the box is when the robot arrives.)
  - At about 20 s, `task_a_demo` adds waypoint D at runtime. At about 25 s it reorders the
    remaining waypoints. Show the log lines in the terminal.
  - The same calls by hand (optional):
    ```bash
    ros2 service call /waypoints/list amr_interfaces/srv/ListWaypoints {}
    ros2 service call /waypoints/reorder amr_interfaces/srv/ReorderWaypoints "{order: [C, Home]}"
    ```
    The order must be a permutation of the remaining names.
  - D is unreachable. With `blocked_policy: retry` it is tried 3 times, then skipped, and the
    mission continues home.
- Say: "Mean waypoint error <from report> m, mission time <from report> s, <from report>
  collisions."

## 1:30-2:15 Task B: branching corridor, behaviour tree (45 s)
```bash
ros2 launch amr_bringup task_b_branches.launch.py run_name:=video_task_b
```
- Show: the tree structure (a slide, or docs/design/04b_task_b_branches.md). Then the robot
  entering each branch.
- Point out:
  - B1 has an open end.
  - B2 is a dead end: the walls are close ahead and on both sides, so the robot classifies it
    and comes back.
  - B3 is blocked by a box. Navigation fails, and the Selector falls back to "skip and report".
  - B4 has an open end. Then the robot goes home.
  - The final `mission_done` event lists each branch outcome next to the expected one.
- Say: "All four outcomes matched the expected ones; mission time <from report> s."

## 2:15-3:15 Task C: corridor coverage (60 s)
```bash
ros2 launch amr_bringup task_c_coverage.launch.py run_name:=video_task_c
```
- Show: the terminal plan line with the measured width W, n lanes and the offsets. Then RViz with
  `/coverage/lane_path`, and the robot following lanes.
- Explain the formula on screen:
  - U = W − 2c − w
  - s_max = w(1 − o)
  - n = ceil(U / s_max) + 1
  - s = U / (n − 1)
  - Example: "W was measured as <from report> m from the LiDAR, so n = <from report> lanes."
- Point out:
  - The lane change: spin to face the corridor middle, drive or back up, then spin to the lane
    heading. Why: the 0.48 m front overhang cannot face a nearby wall.
  - The detour around the box: go to the corridor middle past it, rejoin the lane, and continue.
- End of the run: `python3 scripts/coverage_png.py results/video_task_c` and open
  `results/video_task_c/coverage.png` (green = covered, dark green = covered 2+ times).
- Say: "Coverage <from report> % of the reachable floor, overlap <from report> %."

## 3:15-4:15 Fault: ultrasonic e-stop and LiDAR dropout (60 s)
The fault demo has no Nav2. `fault_driver` drives straight ahead blind, so only the safety gate
can stop the robot. Add `rviz:=true` to open RViz (fixed frame `odom`; there is no map here).

Ultrasonic e-stop on the low box:
```bash
ros2 launch amr_bringup fault_demo.launch.py fault:=ultrasonic headless:=false rviz:=true run_name:=video_fault_us
```
- Show: the 0.12 m box is below the LiDAR plane, so the LiDAR does not see it. The front
  ultrasonics do.
- Terminal: `OK -> SLOW` at 0.50 m, then `STOP_FRONT` at 0.25 m. The robot stops although the
  driver keeps commanding 0.3 m/s.

LiDAR dropout:
```bash
ros2 launch amr_bringup fault_demo.launch.py fault:=lidar headless:=false rviz:=true run_name:=video_fault_lidar
```
- Terminal:
  - scan_relay logs `FAULT START: LiDAR dropout` 12 s after the first scan.
  - The gate goes to `STOP_LIDAR_DROPOUT` within the 0.5 s scan timeout.
  - After 5 s the scans return and the gate recovers to OK on its own.
- Say: "Detection took <from report> s; recovery was automatic."

## 4:15-4:45 Close with the numbers (30 s)
- Show: the results table from docs/report.md.
  - Waypoint error: <from report>
  - EKF vs raw wheel odometry final error: <from report> vs <from report>
  - Coverage and overlap: <from report>
  - Collisions and near-misses: <from report>
- Say one honest limitation, e.g. "the box prediction assumes constant velocity, so when the
  box turns round it is predicted late; Nav2 itself still treats the box as static". End with "Built with AI coding assistance; design decisions and custom algorithms are
  mine and I can explain them."
