# AMR navigation in simulation (HRL assessment, Task 1)

A differential-drive cleaning-style robot in **Gazebo Fortress + ROS 2 Humble** (ros_gz), with
noisy sensors, an EKF, SLAM-built maps and AMCL, Nav2, and an independent safety layer. It runs
three missions:

- **A**: multi-waypoint navigation with a moving obstacle and a waypoint service API.
- **B**: a branching-corridor mission as a behaviour tree (py_trees).
- **C**: a custom corridor coverage planner (boustrophedon lanes computed from the measured width).

Built with AI coding assistance (Claude Code); design decisions and custom algorithms are mine and I can explain them.

Measured results and failure analysis: [docs/report.md](docs/report.md). Per-module design notes
(concept, decisions, what went wrong, how to rebuild): [docs/design/](docs/design/).

## What is in this repository
| Deliverable | Where |
|---|---|
| ROS 2 Humble / Gazebo Fortress workspace, one launch file per task | `src/` (9 packages); `src/amr_bringup/launch/task_a_waypoints.launch.py`, `task_b_branches.launch.py`, `task_c_coverage.launch.py` (plus `mapping.launch.py` and `fault_demo.launch.py`) |
| Architecture and design decisions | this README; [docs/design/](docs/design/) (one note per module); [docs/decisions.md](docs/decisions.md) (dated decision log); [docs/build_journal.md](docs/build_journal.md) |
| Report with measured results (3 runs per task) | [docs/report.md](docs/report.md); tables in `results/summary_task_*.md`; raw runs in `results/<run>/` |
| Dockerfile and unit tests | [docker/Dockerfile](docker/Dockerfile); 213 pytest tests in `src/*/test/` |
| Demo video (3-5 min: tasks A, B, C and a fault) | see [Demo video](#demo-video) below |

## Demo video
Link: **to be added** (recorded from the launch files in this repository; the shot list is in
[docs/video_script.md](docs/video_script.md)). It shows Task A (runtime add/reorder, the blocked
waypoint being skipped, the robot waiting for the moving box), Task B (all four branch outcomes),
Task C (lanes and the detour around the box) and the ultrasonic e-stop on a box below the LiDAR.

## Architecture

```mermaid
flowchart LR
  GZ[Gazebo Fortress<br/>+ ros_gz_bridge] -- joint_states --> WO[wheel_odometry<br/>noisy]
  GZ -- imu --> IC[imu_covariance<br/>gyro bias calib.]
  GZ -- ultrasonic rays x4 --> UR[ultrasonic_to_range]
  GZ -- /scan_raw --> SR[scan_relay<br/>fault injection]
  GZ -- depth points --> NAV2
  WO -- /odom/wheel --> EKF[robot_localization EKF]
  IC -- /imu/data --> EKF
  EKF -- odom->base_footprint --> NAV2
  SR -- /scan --> AMCL[map_server + AMCL<br/>or slam_toolbox]
  AMCL -- map->odom --> NAV2
  SR -- /scan --> NAV2
  UR -- Range x4 --> NAV2
  subgraph NAV2[Nav2]
    direction TB
    BT[bt_navigator] --> PL[NavFn planner]
    BT --> CT[DWB controller]
    BH[behaviours: spin / backup / drive_on_heading]
    CM[(costmaps: obstacle + range + voxel + inflation)]
  end
  M[mission node<br/>A: waypoint_manager<br/>B: branch_mission BT<br/>C: coverage_planner] -- actions --> NAV2
  NAV2 -- /cmd_vel --> SG[safety_gate]
  UR -- Range x4 --> SG
  SR -- /scan age --> SG
  SR -- /scan --> DM[dynamic_obstacle_monitor<br/>Task A: predicts the moving box]
  DM -- /safety/dynamic_hold --> SG
  SG -- /cmd_vel_safe --> GZ
  GZ -- ground truth --> ML[metrics_logger<br/>coverage_tracker]
  ML --> R[(results/run/)]
```

TF: `map -(AMCL)-> odom -(EKF)-> base_footprint -> base_link -> sensors`. Gazebo's perfect
odometry and TF are **not** used; the robot only knows what its noisy sensors tell it. Ground
truth is recorded for evaluation only. Full graph, launch tree and requirement map:
[docs/design/00_architecture.md](docs/design/00_architecture.md).

## Packages

| Package | What is in it |
|---|---|
| `amr_description` | Xacro robot; every dimension and sensor setting in `config/robot.yaml`; RViz config |
| `amr_gazebo` | Worlds `rooms.sdf` (A), `branches.sdf` (B), `coverage.sdf` (C); bridge YAML; spawn |
| `amr_interfaces` | Services for the waypoint manager (add / remove / reorder / list) |
| `amr_drivers` | `wheel_odometry` (noise + scale error), `ultrasonic_to_range`, `imu_covariance` |
| `amr_navigation` | EKF, slam_toolbox, Nav2 params; saved maps |
| `amr_missions` | `waypoint_manager`, `branch_mission` (py_trees), `coverage_math` / `coverage_path` / `coverage_planner` / `coverage_tracker`, mapping `explore` |
| `amr_safety` | `safety_gate` (between /cmd_vel and /cmd_vel_safe), `scan_relay` (LiDAR dropout), `dynamic_obstacle_monitor` (tracks moving objects with the LiDAR and holds forward motion before their predicted path), `fault_driver` |
| `amr_bringup` | One launch file per task, mapping, fault demo |
| `amr_evaluation` | `metrics_logger`, `analyze_mission`, `analyze_odometry`, `square_drive` |

## Robot and sensors (design decisions)

| Item | Value | Why |
|---|---|---|
| Body | 0.60 x 0.50 x 0.15 m, 8 kg, axle 0.12 m from the rear | Cleaner-like footprint; fits the 1.4 m doors and gives 4 lanes in the 2 m coverage corridor |
| Wheels | r = 0.08 m, separation 0.46 m, front ball caster (mu 0) | Simple diff-drive; caster never drags sideways |
| Limits | 0.5 m/s, 1.5 rad/s (DiffDrive); Nav2 uses 0.4 m/s, 1.0 rad/s | Margin below the plugin limits |
| 2D LiDAR | 360 samples, 10 Hz, 0.12-12 m, 1 cm noise, 0.25 m high | RPLIDAR-like; obstacles and localisation |
| Ultrasonics x4 | front and rear pairs, 8 cm high, 30 deg cone, 2 cm-4 m, 1 cm noise | See low obstacles under the LiDAR plane; independent e-stop input |
| Depth camera | 320x240, 15 Hz, 86 deg, tilted 14 deg down, 0.22 m high | Voxel layer: sees the 0.12 m low box the LiDAR misses |
| IMU | 100 Hz, BNO055-like gyro/accel noise and bias | Yaw rate for the EKF (bias calibrated at start-up) |
| Wheel odometry | Own node: Gaussian noise per wheel step + scale error | Realistic drift so the EKF has something to fix |

Footprint for Nav2 is a rectangle x -0.12..0.48, y +-0.25 (+0.02 padding), because
`base_footprint` is on the axle and most of the body is ahead of it.

More decisions with reasons: [docs/decisions.md](docs/decisions.md).

## How to run

### Install (Ubuntu 22.04, ROS 2 Humble)
```bash
sudo apt install ros-humble-ros-gz ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-robot-localization ros-humble-py-trees-ros \
  ros-humble-xacro ros-humble-joint-state-publisher python3-colcon-common-extensions python3-pytest
```
Or Docker (`docker/Dockerfile`, based on `osrf/ros:humble-desktop`). Tested 30 Nov: the image
builds, the full test suite passes inside it (194 tests at the time), and Task A runs headless
to DONE (243.6 s; slower than native because the sensors render on the CPU without a GPU):
```bash
docker build -f docker/Dockerfile -t amr_navsim .
docker run --rm amr_navsim bash -c "python3 -m pytest src/*/test -q"
docker run --rm -v $PWD/results:/ws/results amr_navsim \
  bash scripts/run_headless.sh task_a_waypoints.launch.py docker_task_a mission_done 900
```
(Files in `results/` are then owned by root. GUI from Docker: see the header of the Dockerfile.)

### Build and test
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -m pytest src/*/test -q
```

### Tasks (one launch file each; RViz opens by default, add `headless:=true rviz:=false` for no GUI)
```bash
ros2 launch amr_bringup task_a_waypoints.launch.py      # Task A: waypoints + moving box
ros2 launch amr_bringup task_b_branches.launch.py       # Task B: branch mission (behaviour tree)
ros2 launch amr_bringup task_c_coverage.launch.py       # Task C: corridor coverage
ros2 launch amr_bringup fault_demo.launch.py fault:=ultrasonic rviz:=true   # ultrasonic e-stop
ros2 launch amr_bringup fault_demo.launch.py fault:=lidar rviz:=true        # LiDAR dropout
```
Each run writes `results/<run_name>/` (trajectory.csv, events.csv, launch args). Then:
```bash
ros2 run amr_evaluation analyze_mission results/<run_name>     # waypoint error, clearance, stops
ros2 run amr_evaluation analyze_odometry results/<run_name>    # wheel vs EKF vs AMCL error
python3 scripts/coverage_png.py results/<run_name>             # Task C coverage image
```
Unattended runs (used for every number in the report), e.g.
`bash scripts/run_headless.sh task_a_waypoints.launch.py my_run mission_done 900`
(launch file, run name, regex that ends the run, timeout in s, extra launch args). Keep the regex
free of quotes: `distrobox enter ... --` strips them.

Task A waypoint API while it runs (services from `amr_interfaces`):
```bash
ros2 service call /waypoints/list amr_interfaces/srv/ListWaypoints
ros2 service call /waypoints/reorder amr_interfaces/srv/ReorderWaypoints "{order: [D, C, Home]}"
```

### Maps (already in the repo; rebuild only if a world changes)
```bash
bash scripts/build_maps.sh rooms branches coverage   # slam_toolbox + automatic explore route
```

## Tuning notes
- **Inflation** radius 0.45 m, cost scaling 4.0: keeps paths in the middle of 1.4 m doors without
  closing them.
- **DWB** 0.4 m/s, 1.0 rad/s; goal tolerance 0.15 m / 0.25 rad.
- **Range layer** `input_sensor_type: VARIABLE` (the only valid values in Humble are VARIABLE,
  FIXED and ALL; `ULTRASOUND` crashed the layer).
- **Voxel layer** only in the local costmap, `min_obstacle_height` 0.05 m (sees the low box).
- **Depth cloud frame**: Fortress publishes the cloud x-forward, so it is labelled `camera_link`,
  not the optical frame. With the optical frame it painted a phantom lethal block beside the robot.
- **Behaviour lookahead** `simulate_ahead_time` 0.3 s (default 2.0): the default made Spin look
  past its target yaw and refuse turns next to walls.
- **EKF**: 2D mode; fuses wheel vx and yaw rate plus IMU yaw rate; gyro bias averaged over the
  first 200 IMU samples at rest (robot_localization does not estimate bias).
- **Safety gate**: stop 0.25 m (braking 0.125 m from 0.5 m/s + latency), slow from 0.50 m,
  release at 0.30 m (hysteresis), scan timeout 0.5 s.
- **Moving-obstacle prediction** (design doc 08): a point is unexplained if no unknown or occupied
  map cell is within 0.15 m. A track counts as moving at 0.10–1.0 m/s, and only once it has
  travelled 0.20 m (corners seen from a moving robot jitter but do not travel). The prediction
  covers 5 s with the robot at 0.35 m/s, plus a 0.15 m margin. A hold ends after 0.5 s without
  conflict. Each scan is processed only with TF at its own timestamp.
- **Coverage**: clearance 0.15 m from each wall, requested overlap 0.10, cleaning width = robot
  width 0.50 m. In the 2.0 m corridor: U = 2.0 - 0.3 - 0.5 = 1.2 m, n = ceil(1.2/0.45) + 1 = 4
  lanes, spacing 0.40 m, so the real overlap is 0.20 of the width (rounding up the lane count
  never leaves a gap).

## Results (3 headless runs per task; mean ± std; tables in results/summary_task_*.md, details in docs/report.md)
| Task | Result |
|---|---|
| A (`task_a_run12–14`) | every run DONE: A, B, C, Home reached; D (added at run time, deliberately behind a wall) skipped after 3 tries. 201.4 ± 1.1 s; waypoint error mean 0.080 ± 0.016 m; 0 collisions, 0 near-misses, closest 0.103 m; waited for the moving box 5, 2 and 0 times |
| A before the prediction (`task_a_run4–6`, `summary_task_a_before_prediction.md`) | 0, 1 and 6 collision episodes; one run took 441 s with 41 gate stops |
| B (`task_b_run2–4`) | every run: B1 open end, B2 dead end, B3 blocked -> skipped, B4 open end (all as expected). 198.9 ± 2.4 s; 0 collisions, closest 0.084 m |
| C (`task_c_run6–8`) | every run 4/4 lanes, 151.8 ± 13.0 s; reachable floor 88.8 ± 1.4 % covered (lanes only 78.1 ± 2.7 %, overlap 25.3 % vs 17.6 % from the lane geometry); 0 collisions |
| EKF vs wheel odometry, final position error (mean of 3) | A: 0.112 vs 1.57 m; B: 0.216 vs 5.71 m; C: 0.144 vs 0.77 m |
| Ultrasonic e-stop (`results/fault_ultrasonic`) | STOP_FRONT at 0.24 m; stopped 0.264 m from the low box the LiDAR cannot see |
| LiDAR dropout (`results/fault_lidar`) | stop 0.45 s after the fault, automatic recovery 0.05 s after scans returned |

## Known limitations
- Three measured runs per task: a small sample.
- The moving box drives blind. The robot's prediction assumes the box keeps a constant velocity
  and that the robot drives straight; both are re-checked every scan. Nav2 itself still treats
  the box as static.
- Task C: some lane-end spins next to the outer wall are refused (rear corner swing vs 0.15 m
  clearance); the lane follower recovers. Coverage of all free floor is ~70 % because the strips
  next to the walls (clearance) are never planned; 90 % of the reachable floor is covered.
- The ultrasonic cone only looks up (0..+15 deg): obstacles lower than 8 cm are missed.
- The range layer leaves scattered marks on open floor in the global costmap: wide ultrasonic arcs
  that land beside walls seen at an angle (up to ~200 cells in Task C). No measurable effect on
  the missions (A/B test in design doc 03); keeping the range layer only in the local costmap
  would remove them.
- Gazebo's IMU orientation is noise-free, so it is not fused (only the gyro rate is).
- Gyro bias is calibrated once at start-up from 200 samples (2 s, robot still). The leftover
  bias (~0.0024/sqrt(200) = 1.7e-4 rad/s) gives ~2 deg EKF heading drift in 3 min (Task A run4);
  AMCL removes it in the map frame. More samples would reduce it.
- The safety gate runs on the same machine as Nav2; a real robot would add a hardware e-stop.
- Docker: only the headless path was tested (build, tests, Task A); GUI forwarding was not.
