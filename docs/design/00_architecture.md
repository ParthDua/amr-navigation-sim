# 00 Architecture: nodes, topics, TF, launch structure

All topic names below were read from the launch files, `src/amr_gazebo/config/bridge.yaml`
and the node sources (create_publisher / create_subscription / ActionClient calls), not from memory.

## Concept in simple steps
1. **Gazebo Fortress** simulates the world and the robot. `ros_gz_bridge` turns Gazebo topics into
   ROS topics (sensors out, one velocity command in).
2. **Drivers** clean up the raw sensor data: noisy wheel odometry from the joint angles, Range
   messages from the ultrasonic ray fans, covariances for the IMU.
3. **EKF** (robot_localization) fuses wheel odometry and gyro yaw rate into `/odometry/filtered`
   and the TF `odom -> base_footprint`.
4. **Localisation**: slam_toolbox (only for mapping) or map_server + AMCL (task runs). Either one
   publishes `map -> odom`.
5. **Nav2** plans and drives. Its velocity command goes through the **safety gate**, which can
   slow or stop it, before it reaches Gazebo.
6. **Mission nodes** (one set per task) send goals to Nav2. **metrics_logger** records
   everything for the report.

## Node and topic graph
```mermaid
flowchart LR
  subgraph GZ[Gazebo Fortress + ros_gz_bridge]
    GZS[gz sim world + amr model]
  end
  GZS -- /joint_states --> WO[wheel_odometry]
  GZS -- /imu/data_raw --> IC[imu_covariance]
  GZS -- "/ultrasonic/&lt;name&gt;/scan/points (x4)" --> UR[ultrasonic_to_range]
  GZS -- /scan_raw --> SR[scan_relay]
  GZS -- /camera/depth/points --> LCM
  GZS -- /ground_truth/odom --> ML[metrics_logger]
  GZS -- /ground_truth/odom --> CT[coverage_tracker]
  GZS -. "/odom/gz_perfect (reference only, unused)" .-> X[ ]

  WO -- /odom/wheel --> EKF[ekf_filter_node]
  IC -- /imu/data --> EKF
  EKF -- "/odometry/filtered + TF odom->base_footprint" --> NAV2
  UR -- "/ultrasonic/&lt;name&gt;/range (x4)" --> SG[safety_gate]
  UR -- range --> LCM
  SR -- /scan --> LOC[AMCL or slam_toolbox]
  SR -- /scan --> LCM
  SR -- /scan --> SG
  MS[map_server] -- /map --> LOC
  MS -- /map --> CT
  LOC -- "TF map->odom" --> NAV2

  subgraph NAV2[Nav2: navigation_launch.py]
    BT[bt_navigator] --> PS[planner_server + global_costmap]
    BT --> CS[controller_server + local_costmap]
    BS[behavior_server: spin, backup, drive_on_heading, wait]
    CS -- cmd_vel_nav --> VS[velocity_smoother]
    LCM[(local_costmap: obstacle + voxel + range + inflation)]
  end
  VS -- /cmd_vel --> SG
  BS -- /cmd_vel --> SG
  SG -- /cmd_vel_safe --> GZS
  SG -- "/safety/status, /safety/stopped" --> ML

  subgraph MISSION[mission nodes, one set per task]
    WM[waypoint_manager + task_a_demo + moving_obstacle]
    BM[branch_mission py_trees]
    CP[coverage_planner]
  end
  WM -- navigate_to_pose --> BT
  BM -- navigate_to_pose --> BT
  CP -- "navigate_to_pose, follow_path, spin, backup, drive_on_heading" --> NAV2
  CP -- "/coverage/plan, /coverage/segment" --> CT
  MISSION -- /mission/events --> ML
  CT -- /coverage/stats --> OUT[(results/&lt;run&gt;/)]
  ML --> OUT
```
`<name>` is `us_front_left`, `us_front_right`, `us_rear_left` or `us_rear_right`.

Other topics and services:
- Task A: `moving_obstacle` publishes `/moving_box/cmd_vel`. A second bridge (`box_bridge`) maps
  it to Gazebo's `/model/moving_box/cmd_vel`.
- Task A: `waypoint_manager` offers the services `/waypoints/add`, `/waypoints/remove`,
  `/waypoints/reorder` and `/waypoints/list` (amr_interfaces), plus `/mission/start` and
  `/mission/cancel` (std_srvs/Trigger). `task_a_demo` calls add, reorder and list during the run.
- `scan_relay` offers `/fault/lidar_dropout` (std_srvs/SetBool) and can also follow a scheduled
  dropout (`dropout_start_sec`, `dropout_duration_sec`).
- Waiting for Nav2: `branch_mission` and `coverage_planner` call `/bt_navigator/get_state` before
  their first goal.
- `coverage_planner` publishes `/coverage/lane_path` (nav_msgs/Path) for RViz.
- The global costmap uses `static_layer` (`/map`), `obstacle_layer` (`/scan`), `range_layer` and
  `inflation_layer`. The depth camera feeds only the local costmap's `voxel_layer`.

## The cmd_vel chain (who may move the robot)
```
controller_server --cmd_vel_nav--> velocity_smoother --/cmd_vel--+
behavior_server (spin, backup, drive_on_heading) --/cmd_vel-------+--> safety_gate --/cmd_vel_safe--> bridge --> gz /cmd_vel --> DiffDrive
teleop / fault_driver ------------------------------/cmd_vel-----+
```
- The remaps `cmd_vel -> cmd_vel_nav` (controller) and `cmd_vel_smoothed -> cmd_vel` (smoother)
  are in Humble's `nav2_bringup/launch/navigation_launch.py`.
- The bridge only takes `/cmd_vel_safe` into Gazebo, so nothing can bypass the gate.
- Gate states (`amr_safety/safety_logic.py`): OK, SLOW, IDLE, STOP_FRONT, STOP_REAR,
  STOP_LIDAR_DROPOUT and STOP_NO_SENSOR_DATA.
  - STOP_LIDAR_DROPOUT is a full stop: vx = 0 and wz = 0.
  - STOP_FRONT, STOP_REAR and STOP_NO_SENSOR_DATA block only the linear motion towards the
    obstacle and keep wz, so the robot can still turn away.

## TF tree
```
map --(AMCL, or slam_toolbox while mapping)--> odom --(EKF)--> base_footprint
    --(robot_state_publisher)--> base_link --> lidar_link, imu_link, camera_link --> camera_optical_frame,
                                               us_front_left_link, us_front_right_link,
                                               us_rear_left_link, us_rear_right_link,
                                               left_wheel, right_wheel, caster_link
```
- Each edge has exactly one publisher. The Gazebo DiffDrive TF is not bridged.
- `base_footprint` is on the floor under the wheel axle.
- The depth point cloud is labelled `camera_link`, not the optical frame. Fortress publishes the
  cloud in x-forward / z-up axes (see 01_robot_and_sensors.md, problem 9).

## Launch structure
```
task_a_waypoints.launch.py  (headless, rviz, demo, run_name)
task_b_branches.launch.py   (headless, rviz, run_name)
task_c_coverage.launch.py   (headless, rviz, run_name, overlap, clearance)
  └─ nav.launch.py  (world, headless, x, y, yaw, slam, map, safety, rviz, nav2_params)
       ├─ base.launch.py  (world, headless, x, y, yaw, safety)
       │    ├─ amr_gazebo/sim.launch.py  (world, headless, x, y, yaw)
       │    │    gz_sim (ros_gz_sim), robot_state_publisher, create (spawn), parameter_bridge
       │    ├─ wheel_odometry, ultrasonic_to_range, imu_covariance, ekf_filter_node
       │    └─ amr_safety/safety.launch.py  (use_sim_time, safety_params)  if safety:=true
       │         scan_relay, safety_gate
       ├─ map_server + amcl + lifecycle_manager_localization   if slam:=false
       ├─ slam_toolbox online_async_launch.py                    if slam:=true
       ├─ nav2_bringup/navigation_launch.py  (params_file:=nav2_params)
       └─ rviz2  if rviz:=true
  + mission nodes of the task
  + amr_evaluation/metrics.launch.py  (run_name, output_dir, use_sim_time, metrics_params)

mapping.launch.py (world, headless, rviz)   -> nav.launch.py slam:=true with the merged mapping params + explore
fault_demo.launch.py (fault, headless, run_name) -> base.launch.py safety:=false + safety_gate
                                                    + scan_relay (dropout schedule) + fault_driver + metrics
sim_teleop.launch.py (world, headless)      -> sim.launch.py + rviz2 (Thursday milestone)
```
Spawn poses: Task A (1.0, 1.0, 0) in rooms.sdf, Task B (1.0, 0.0, 0) in branches.sdf, Task C
(1.0, 0.0, 0) in coverage.sdf. Fault scenarios are in `amr_bringup/config/faults.yaml`.

## Where each brief requirement lives
| Requirement (Task 1) | Where |
|---|---|
| Diff-drive robot, sensors with noise | `amr_description` (urdf, `config/robot.yaml`), 01_robot_and_sensors.md |
| Worlds (rooms, branching corridor, coverage corridor) | `amr_gazebo/worlds/*.sdf`, 02_worlds.md |
| Wheel odometry with noise | `amr_drivers/wheel_odometry.py`, `config/drivers.yaml` |
| EKF | `amr_navigation/params/ekf.yaml`, node in base.launch.py |
| SLAM, then localisation on the map | mapping.launch.py + slam_toolbox, `scripts/build_maps.sh`; AMCL in nav.launch.py |
| Ultrasonics in the costmap | `range_layer` in both costmaps (`params/nav2.yaml`), `ultrasonic_to_range.py` |
| Depth-camera function | `voxel_layer` on `/camera/depth/points` in the local costmap (low box under the LiDAR plane) |
| Task A: multi-waypoint, add/remove/reorder, blocked policy | `amr_missions/waypoint_manager.py`, `waypoint_logic.py`, `amr_interfaces/srv`, `config/task_a.yaml` |
| Task A: moving obstacle | `moving_obstacle.py` + `amr_gazebo/models/moving_box.sdf` |
| Task B: behaviour tree mission | `amr_missions/branch_mission.py` (py_trees, py_trees_ros), `config/task_b.yaml` |
| Task C: custom coverage | `coverage_math.py` (lane formula), `coverage_path.py` (lane change), `coverage_planner.py`, `coverage_tracker.py` |
| Safety layer, at least two faults | `amr_safety/safety_gate.py`, `scan_relay.py`, `fault_driver.py`, `fault_demo.launch.py` |
| Metrics (waypoint error, time, collisions, EKF vs raw, coverage %) | `amr_evaluation` (metrics_logger, analyze_mission, analyze_odometry), `results/` |
| YAML parameters, one launch per task | `*/config/*.yaml`, `*/params/*.yaml`; `amr_bringup/launch/task_*.launch.py` |
| Tests | `src/*/test` (pytest) |
| Docker | `docker/Dockerfile`, `docker/entrypoint.sh` |

## Decisions and why
| Decision | Why | Rejected |
|---|---|---|
| One base.launch.py shared by every task | Sim, drivers, EKF and safety are identical in all tasks; one place to change them | Copying the nodes into each task launch |
| Safety gate between Nav2 and the bridge | It is independent of Nav2: it still works if the planner or controller misbehaves (fault_driver proves this) | Relying on Nav2's costmaps only |
| LiDAR through scan_relay | Gives a reproducible LiDAR dropout fault without touching Gazebo | Killing the bridge (not repeatable, kills other topics too) |
| Ground truth only for evaluation | Navigation must use only realistic data; ground truth measures the error | Using ground truth for coverage planning |
| Unique launch argument names per package (`nav2_params`, `safety_params`, `metrics_params`) | Launch configurations are global in Humble: a `params_file` argument leaked into the included safety launch | Generic `params_file` everywhere |

## How to check
```bash
ros2 launch amr_bringup task_a_waypoints.launch.py      # any task
ros2 node list                    # nodes above
ros2 topic info /cmd_vel_safe -v  # publisher: safety_gate only
ros2 run tf2_tools view_frames    # map -> odom -> base_footprint, one publisher per edge
rqt_graph                         # compare with the mermaid graph
```

## Rebuild from scratch
1. Robot: Xacro + `robot.yaml` + Gazebo sensor tags (doc 01).
2. `sim.launch.py` and `bridge.yaml`: bridge `/scan` as `/scan_raw`, drive from `/cmd_vel_safe`,
   keep the perfect odometry and TF out.
3. Drivers and EKF, then `base.launch.py` (docs 01, 06).
4. Maps with `mapping.launch.py` and `scripts/build_maps.sh`, then `nav.launch.py` with AMCL
   (doc 03).
5. Safety layer (doc 06), mission nodes (docs 04, 04b, 05a), metrics (doc 07), and one task launch
   per task that includes nav.launch.py.

## Interview questions
- Why does the bridge never connect `/cmd_vel` directly to Gazebo?
- Which node publishes each TF edge, and what breaks if two nodes publish `odom -> base_footprint`?
- Why do Nav2's behaviours bypass the velocity smoother, and why is that still safe here?
- Why is the depth camera only in the local costmap?
- What would change to run this on a real robot? (No ground truth, no bridge, real driver topics,
  `use_sim_time` false, and the safety gate moves closer to the motor driver.)
