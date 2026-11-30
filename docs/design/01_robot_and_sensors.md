# 01 — Robot model, sensors and Gazebo bridge

Status: built and tested (commit `eeb8446`). I confirmed teleop in the Gazebo GUI by hand.

Files:
- `src/amr_description/config/robot.yaml`: every number lives here
- `src/amr_description/urdf/inertial_macros.xacro`: inertia of a box, cylinder and sphere
- `src/amr_description/urdf/amr.urdf.xacro`: links and joints
- `src/amr_description/urdf/amr.gazebo.xacro`: friction, sensors, plugins
- `src/amr_description/launch/display.launch.py`, `src/amr_description/rviz/amr.rviz`
- `src/amr_gazebo/worlds/corridor.sdf`, `src/amr_gazebo/config/bridge.yaml`, `src/amr_gazebo/launch/sim.launch.py`
- `src/amr_bringup/launch/sim_teleop.launch.py`

---

## 1. Concept in simple steps

1. **Links and joints.** A URDF is a tree of rigid *links* connected by *joints*.
   - A `fixed` joint is used for the sensors and caster.
   - A `continuous` joint is used for the wheels, which can spin forever.
   - `robot_state_publisher` turns this tree into the **TF tree**: one transform per joint.
2. **Each link has three descriptions.**
   - *Visual* is what you see.
   - *Collision* is the shape physics uses.
   - *Inertial* is the mass and the 3×3 inertia matrix. Gazebo ignores the visual. A wrong inertia makes the robot jitter, tip over or spin badly.
3. **Xacro + YAML.** Xacro is URDF with variables, maths and macros. `robot.yaml` holds every dimension, mass and noise value, and the Xacro reads it with `xacro.load_yaml(...)`. Changing one number (for example `wheel.separation`) updates the model, the inertia and the DiffDrive plugin together.
4. **Gazebo sensors and plugins.**
   - `<gazebo>` blocks add things that plain URDF has no tags for: friction (`mu1`/`mu2`), `<sensor>` blocks with `<noise>`, and *system plugins*.
   - The plugins are DiffDrive (drives the wheels from cmd_vel), JointStatePublisher (wheel angles) and OdometryPublisher (ground truth).
   - The world file also has to load the systems that make sensors work: Sensors (ogre2 rendering for the LiDAR and camera), Imu and Magnetometer.
5. **ros_gz bridge.** Gazebo has its own topics (ignition.msgs). `parameter_bridge` copies each one listed in `bridge.yaml` to a ROS topic, converting the message type. Sensors go Gazebo → ROS; commands go ROS → Gazebo.

---

## 2. Robot dimensions and why

| Item | Value | Why |
|---|---|---|
| Chassis L × W × H | 0.60 × 0.50 × 0.15 m | The brief asks for a "wide chassis". 0.50 m is a cleaner-like cleaning width, gives 4 lanes in a 2.0 m corridor, and fits a 0.9 m door with margin |
| Ground clearance | 0.04 m | Chassis underside to floor |
| Axle offset | 0.12 m | The rear edge is 0.12 m behind the axle, so the drive wheels are at the **rear**, as asked |
| Wheel radius / width | 0.08 / 0.05 m | Small, typical indoor AMR wheel |
| Wheel separation | 0.46 m | Centre to centre. Fits inside the 0.50 m body |
| Caster | sphere r = 0.04 m at x = +0.40 m | One front caster. Its radius equals its centre height, so it touches the floor |
| Friction | wheels μ = 1.0, caster μ = 0.0 | Wheels grip; the caster slides, so it never drags the robot sideways or resists turning |
| Drive limits | 0.5 m/s, 1.5 rad/s, 1.0 m/s², 2.0 rad/s² | Indoor cleaning speeds |
| Total mass | 9.5 kg | Body 8.5 kg (8.0 chassis + 0.2 caster + 0.17 lidar + 4 × 0.01 ultrasonics + 0.07 camera + 0.02 imu) plus 2 × 0.5 kg wheels. The SDF shows the merged body as 8.5 kg |

**Frames.**
- `base_footprint` is on the floor under the axle. Nav2 and the EKF use it.
- `base_link` sits on the wheel axle, at a height equal to the wheel radius (0.08 m). A differential-drive robot rotates about the midpoint of its axle, so placing `base_link` there makes a pure rotation a pure change in yaw, with no x/y motion of the frame. The diff-drive kinematics are then exactly the textbook ones.
- The chassis centre is at x = 0.18 m (= 0.60/2 − 0.12) and z = +0.035 m relative to `base_link`.

**Sensor heights (above the floor), chosen so that a 0.12 m-tall box shows why the ultrasonics and depth camera exist:**

| Sensor | Height | Position (base_link) | Effect |
|---|---|---|---|
| 2D LiDAR | 0.25 m (scan plane) | x = 0.25 | The scan plane passes **over** a 0.12 m box: the LiDAR can't see it |
| 4 ultrasonics | 0.08 m | front x = 0.48, rear x = −0.12, y = ±0.15; rear ones yawed by π | The beam at 8 cm hits the 0.12 m box |
| Depth camera | 0.22 m (below the LiDAR plane; was 0.30 m, see "What went wrong"), pitched down 0.25 rad (~14°) | x = 0.46 | Sees the floor and low obstacles ahead (for the planned voxel layer or cliff check) |
| IMU (BNO055) | 0.12 m | x = 0, y = 0 (on the rotation centre) | No centripetal acceleration from turning in place |

---

## 3. Inertia

Formulas (solid, uniform density, about the centre of mass), from `inertial_macros.xacro`:
- box: `Ixx = m(y²+z²)/12`, `Iyy = m(x²+z²)/12`, `Izz = m(x²+y²)/12`
- cylinder (axis along z): `Ixx = Iyy = m(3r²+h²)/12`, `Izz = m r²/2`
- sphere: `I = 2 m r²/5`

Computed values:

| Link | Mass | Ixx | Iyy | Izz (kg·m²) |
|---|---|---|---|---|
| Chassis (box 0.60 × 0.50 × 0.15) | 8.0 | 8(0.25+0.0225)/12 = **0.1817** | 8(0.36+0.0225)/12 = **0.2550** | 8(0.36+0.25)/12 = **0.4067** |
| Wheel (cyl r = 0.08, h = 0.05) | 0.5 | 0.5(0.0192+0.0025)/12 = **9.04e-4** | **9.04e-4** | 0.5·0.0064/2 = **1.6e-3** |
| Caster (sphere r = 0.04) | 0.2 | 2·0.2·0.0016/5 = **1.28e-4** | same | same |

Sensor links get small box or cylinder inertials. This matters: the URDF→SDF converter **drops a link that has no inertial**, and its sensor goes with it. The exception is `camera_optical_frame`, which only needs to exist in TF.

The wheel's Izz is about its spin axis. The wheel joint has `rpy = (−π/2, 0, 0)`, which turns the cylinder's z axis to point along +y (left). A positive rotation about that axis then rolls the robot forward.

---

## 4. Sensors

| Sensor | Gazebo type | Gazebo topic → ROS topic | Rate | Range / size | Noise | frame_id |
|---|---|---|---|---|---|---|
| 2D LiDAR | `gpu_lidar` | `/scan` → `/scan` | 10 Hz | 360 samples over [−π, π − 2π/360]; 0.12–12 m | Gaussian σ = 0.01 m | `lidar_link` |
| Ultrasonic × 4 | `gpu_lidar`, 5 × 3 rays | `/ultrasonic/<name>/scan/points` → same name (PointCloud2) | 10 Hz | horizontal ±0.26 rad (0.52 cone, ~30°), vertical 0 to +0.26 rad; 0.02–4 m | σ = 0.01 m | `us_<pos>_link` |
| Depth camera | `depth_camera` | `/camera/depth` → `/camera/depth/image_raw`; `/camera/depth/points` → same; `/camera/camera_info` → `/camera/depth/camera_info` | 15 Hz | 320 × 240, hfov 1.5 rad (~86°), 0.1–5 m | σ = 0.01 | `camera_optical_frame` |
| IMU (gyro, accel, orientation) | `imu` | `/imu` → `/imu/data_raw` | 100 Hz | — | gyro σ = 0.0024 rad/s (bias σ 0.0005); accel σ = 0.0147 m/s² (bias σ 0.005) | `imu_link` |
| Magnetometer | `magnetometer` | `/magnetometer` → `/imu/mag` | 100 Hz | — | σ = 1.0e-6 T per axis | `imu_link` |

The `<name>` values are `us_front_left`, `us_front_right`, `us_rear_left` and `us_rear_right`.

**Justification of the noise values.**
- **BNO055 IMU.** The datasheet gives a *noise density* (noise per √Hz). The noise per sample is the density × √(sample rate):
  - Gyro: 0.014 °/s/√Hz × √100 = 0.14 °/s = 0.14 × π/180 = **0.0024 rad/s**.
  - Accel: 150 µg/√Hz × √100 = 1.5 mg = 1.5e-3 × 9.81 = **0.0147 m/s²**.
  - The bias terms add a constant offset drawn once per run, which is realistic for a MEMS IMU.
- **Magnetometer:** σ = 1 µT. The BNO055's resolution is 0.3 µT, and indoor fields are noisier than that.
- **LiDAR:** σ = 1 cm, typical of an RPLIDAR-class 2D scanner, whose quoted accuracy is about 1% at a few metres.
- **Ultrasonic:** HC-SR04-like (2 cm–4 m, wide cone). **Fortress has no sonar sensor**, so each one is a tiny GPU LiDAR: a fan of 5 × 3 rays spread over the beam cone. A real sonar reports the **closest echo** in its cone. The planned `ultrasonic_to_range` node (Phase 1) takes the minimum over the 15 rays and publishes `sensor_msgs/Range`.
- **Depth camera:** σ = 1 cm, a simple stand-in for RealSense-like depth noise. Real depth noise grows with distance; that's a known simplification.
- **Wheel odometry:** Gazebo's DiffDrive odometry has **no noise**. A noisy odometry node is planned for Phase 1 (see §6).

**Plugins on the model** (`amr.gazebo.xacro`):
- **DiffDrive:** reads `cmd_vel` and publishes `odom` and `tf` (`odom → base_footprint`) at 50 Hz. The odometry is perfect and *temporary*.
- **JointStatePublisher:** publishes `joint_states` (wheel angles).
- **OdometryPublisher:** publishes `ground_truth/odom` (frame `world` → `base_footprint`, 2D, 50 Hz) for **evaluation only**. Its TF goes to `ground_truth/tf`, which is not bridged.

**Planned in Phase 1 (not done yet):**
- The perfect `/odom` and `/tf` from DiffDrive stop being bridged. They are replaced by a noisy `wheel_odometry` node and the `robot_localization` EKF, which then publishes `odom → base_footprint`.
- The LiDAR is bridged as `/scan_raw`, and `scan_relay` republishes it as `/scan`, so a LiDAR dropout can be injected.
- Gazebo's `/cmd_vel` is fed from ROS `/cmd_vel_safe`, the output of `safety_gate`.

---

## 5. TF tree and measured topics

```
odom                      (published by DiffDrive for now; by the EKF from Phase 1)
└── base_footprint        (floor, under the axle)
    └── base_link         (+0.08 z, on the axle)
        ├── left_wheel        (continuous, y +0.23)
        ├── right_wheel       (continuous, y -0.23)
        ├── caster_link       (x 0.40, z -0.04)
        ├── lidar_link        (x 0.25, z 0.17)
        ├── us_front_left_link   (x 0.48,  y  0.15, z 0)
        ├── us_front_right_link  (x 0.48,  y -0.15, z 0)
        ├── us_rear_left_link    (x -0.12, y  0.15, z 0, yaw pi)
        ├── us_rear_right_link   (x -0.12, y -0.15, z 0, yaw pi)
        ├── camera_link       (x 0.46, z 0.22, pitch 0.25)
        │   └── camera_optical_frame  (rpy -pi/2, 0, -pi/2: z forward, x right, y down)
        └── imu_link          (z 0.04)
```

The fixed transforms come from `robot_state_publisher` on `/tf_static`. The wheel transforms come from it on `/tf`, using `/joint_states`.

**Measured in the headless test** (`ros2 topic hz`, corridor world):

| Topic | Rate |
|---|---|
| `/scan` | 9.96 Hz |
| `/imu/data_raw` | 98.7 Hz |
| `/imu/mag` | 99.3 Hz |
| `/odom` | 49.4 Hz |
| `/joint_states` | ~992 Hz (one per 1 ms physics step; the plugin has no rate setting) |
| `/camera/depth/image_raw`, `/camera/depth/points`, `camera_info` | 15.1 Hz |
| `/ultrasonic/*` | ~9.9 Hz |
| `/ground_truth/odom` | 49.6 Hz |
| `/clock` | ~978 Hz |

**Checks that passed:**
- `tf2_echo odom us_front_left_link` gave (0.480, 0.150, 0.080).
- The rear ultrasonics read **0.876 m** to the back wall at spawn. Geometry: 4.0 − 3.12 = 0.88 m.
- After the robot drove forward 0.95 m, they read **1.83 m**. Geometry: 4.0 − 2.17 = 1.83 m.
- The front-right ultrasonic saw the 0.12 m box (2.43 m) that the LiDAR can't see.

---

## 6. Problems hit and fixes

1. **Frame names after fixed-joint lumping.**
   - *Problem:* when URDF is converted to SDF, every link attached by a fixed joint is merged into its parent body (the SDF has only `base_footprint`, `left_wheel` and `right_wheel`). Sensors would then publish frames like `amr/base_footprint/lidar`.
   - *Fix:* `<ignition_frame_id>` on every sensor (the Fortress tag name; it's `gz_frame_id` from Garden onwards). Data now carries `lidar_link`, `us_front_left_link` and so on, which match the TF tree.
2. **Ultrasonics hitting the floor.**
   - *Problem:* at 8 cm height, even rays tilted 3° down (−0.05 rad) hit the floor at about 1.5 m, so every sensor always read about 1.5 m.
   - *Fix:* the vertical cone goes from 0 to +0.26 rad (pointing up only), like real robots that tilt sonars upwards.
   - *Known limitation:* obstacles **lower than 8 cm** are missed by the ultrasonics.
3. **The LaserScan conversion drops rays.**
   - *Problem:* the bridge's LaserScan conversion copied only the first row (5 of 15 ranges) of the 5 × 3 fan. Gazebo itself showed `count: 5, vertical_count: 3` with 15 ranges.
   - *Fix:* bridge the `…/scan/points` PointCloud2 instead, which carries all 15 points.
4. **DiffDrive holds the last command.** Fortress's DiffDrive keeps executing the last `cmd_vel` forever; there's no timeout. Anything that commands the robot must send zero to stop it. The planned safety gate therefore publishes continuously and sends zero on a stop or a stale command.
5. **Perfect odometry.** DiffDrive odometry is noise-free. It is bridged *temporarily*, only so teleop has an `odom` frame. It is marked temporary in the Xacro, in `bridge.yaml` and in the commit. Phase 1 replaces it.
6. **Leftover headless Gazebo.** After a scripted test, `ign gazebo -s` kept running and using RAM. After each run, check with `pgrep -fa "ign gazebo"` and `kill` it. It can remain as a harmless `<defunct>` entry.
7. Harmless log line: `libEGL warning: egl: failed to create dri2 screen`. Rendering falls back and the sensors still work.
8. **The LiDAR saw the camera mast (found 30 Nov in the first Task A run).**
   - *Problem:* the camera sat at 0.30 m on a 2 cm mast from the chassis top (0.19 m). The mast
     crossed the LiDAR plane (0.25 m) 0.18-0.21 m ahead of the LiDAR, so every scan had points
     inside the robot footprint (the metrics logger's clearance was 0.000 m in every row) and a
     ~5 degree blind spot straight ahead.
   - *Fix:* camera height 0.22 m (mast 0.19-0.22 m, below the LiDAR plane). Lesson: check sensor
     self-occlusion by looking at the scan with the robot in free space.
9. **Depth point cloud in the wrong frame (found 30 Nov in Task C).**
   - *Problem:* Nav2's spin/backup failed with "Collision Ahead" in open space. A probe of the
     local costmap showed a lethal block 0.3-0.6 m to the robot's right where the world is empty.
     Fortress publishes the depth point cloud x-forward / z-up (one message: x 0.21..4.72 m, floor
     at z = -0.20 m), but the sensor was labelled `camera_optical_frame` (z-forward). TF rotated
     every point by 90 degrees, so the floor ahead was drawn beside the robot.
   - *Fix:* the depth sensor's `ignition_frame_id` is `camera_link` (x forward). The optical frame
     stays in the TF tree for image consumers; only the point cloud is used (voxel layer).
   - Task A/B runs before this fix had the phantom in their local costmaps (it made several
     recovery behaviours fail); they were re-run after the fix (results/task_a_run4,
     task_b_run2; older runs kept for comparison).

---

## 7. How to run and test

ROS 2 runs inside the `humble` distrobox. Build first:
```bash
distrobox enter humble -- bash -c "source /opt/ros/humble/setup.bash && cd ~/projects/AMR_NavSim_T1 && colcon build --symlink-install"
```

**Model only, in RViz (no Gazebo):**
```bash
distrobox enter humble -- bash -c "cd ~/projects/AMR_NavSim_T1 && source install/setup.bash && ros2 launch amr_description display.launch.py"
```

**Check the Xacro and URDF without a GUI:**
```bash
distrobox enter humble -- bash -c "cd ~/projects/AMR_NavSim_T1 && source install/setup.bash && xacro src/amr_description/urdf/amr.urdf.xacro > /tmp/amr.urdf && check_urdf /tmp/amr.urdf && ign sdf -p /tmp/amr.urdf | grep -c '<sensor'"
```
`check_urdf` should print the tree, and the sensor count should be **8**: lidar, 4 ultrasonics, depth camera, IMU, magnetometer.

**Headless simulation test** (in one distrobox shell, after sourcing `install/setup.bash`):
```bash
ros2 launch amr_gazebo sim.launch.py headless:=true &
ros2 topic list
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
ros2 run tf2_tools view_frames
```
The first `cmd_vel` drives the robot; the empty one stops it, because DiffDrive holds the last command. After the test, `kill %1` and check that no `ign gazebo` process is left over.

**GUI and teleop.** Terminal 1 opens Gazebo and RViz:
```bash
distrobox enter humble -- bash -c "cd ~/projects/AMR_NavSim_T1 && source install/setup.bash && ros2 launch amr_bringup sim_teleop.launch.py"
```
Terminal 2 runs teleop (`i` forward, `j`/`l` turn, `k` stop):
```bash
distrobox enter humble -- bash -c "cd ~/projects/AMR_NavSim_T1 && source install/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard"
```
In RViz, drive at the orange box (x = 1.0, y = 0.3): the red LiDAR points pass over it, while the orange ultrasonic points and the depth points land on it.

---

## 8. Rebuild from scratch

1. **Install** in the humble distrobox: `ros-humble-ros-gz` (this also brings Gazebo Fortress; its command is `ign gazebo`, not `gz`). Check: `ros2 pkg prefix ros_gz_sim`.
2. **Create packages:**
   - `amr_description` and `amr_gazebo` as ament_cmake packages that only `install(DIRECTORY ...)` their `urdf rviz config launch` and `worlds launch config` folders.
   - `amr_bringup` the same way.
   - Check: `colcon build` passes.
3. **Write `robot.yaml`** with the dimensions in §2 and the sensor values in §4.
4. **Write `inertial_macros.xacro`** with the three formulas. Each macro takes `m`, the sizes and an `*origin` block.
5. **Write `amr.urdf.xacro`:**
   - Load the YAML: `xacro:property name="P" value="${xacro.load_yaml('$(find amr_description)/config/robot.yaml')}"`.
   - Add `base_footprint` → (fixed, z = R) → `base_link` with the chassis box offset to x = L/2 − axle_offset.
   - Add two continuous wheel joints at y = ±separation/2 with `rpy=(-π/2,0,0)` and axis z.
   - Add the fixed caster sphere and fixed sensor links, each with a small inertial, plus `camera_optical_frame` with `rpy=(-π/2,0,-π/2)`.
   - Check: `xacro … > amr.urdf && check_urdf amr.urdf` shows 1 root and 12 children under `base_link`.
6. **Write `amr.gazebo.xacro`:**
   - `mu1`/`mu2` per wheel and for the caster.
   - The `gpu_lidar` LiDAR, 4 ultrasonic `gpu_lidar` fans (vertical 0..cone_up), `depth_camera`, and `imu` plus `magnetometer`, each with `<topic>` and `<ignition_frame_id>`.
   - The DiffDrive, JointStatePublisher and OdometryPublisher plugins.
   - Check: `ign sdf -p amr.urdf` succeeds and shows 8 `<sensor>` blocks, with caster `<mu>0</mu>`.
7. **Write the world** (`corridor.sdf`): physics at 1 ms; the Physics, UserCommands, SceneBroadcaster, Sensors (`<render_engine>ogre2</render_engine>`), Imu and Magnetometer systems; a ground plane and static walls. Check: `ign sdf -k corridor.sdf` prints `Valid.`.
8. **Write `bridge.yaml`:** one entry per topic with `ros_topic_name`, `gz_topic_name`, `ros_type_name`, `gz_type_name` and `direction` (ultrasonics as PointCloud2 ↔ `ignition.msgs.PointCloudPacked`).
9. **Write `sim.launch.py`:**
   - Include `ros_gz_sim/gz_sim.launch.py` with `gz_args = "-r [-s] <world>"`.
   - Run `robot_state_publisher` (`use_sim_time: true`) and `ros_gz_sim create -topic robot_description -name amr -x -3.0 -z 0.02`.
   - Run `parameter_bridge` with `config_file`.
   - Check: all topics appear with the §5 rates, and `tf2_echo odom base_footprint` works.
10. **Check the sensors physically:** the rear ultrasonics should read the distance to the back wall that the geometry predicts. Driving forward should change it by the distance driven.
11. **Add `sim_teleop.launch.py`** (sim + RViz) and drive with `teleop_twist_keyboard`.

---

## 9. Interview questions (short answers)

1. **Why put `base_link` on the axle?** A diff-drive robot rotates about the midpoint of its axle. With the frame there, turning in place changes only yaw, and the kinematics (v = (vR+vL)/2, ω = (vR−vL)/b) apply directly to the frame Nav2 controls.
2. **What if the caster had μ = 1?** It would resist sliding sideways and dragging during turns. That adds a scrubbing torque: turns become jerky and drift, the robot can stall, and odometry error grows.
3. **Which obstacle does the LiDAR miss but the ultrasonics catch? And the reverse?** A box 0.12 m tall: it's below the 0.25 m scan plane but hit by the 0.08 m beam. The ultrasonics now miss anything under 8 cm (the cone points only upwards), and narrow things outside their ±15° cone. Glass is also poorly modelled in Gazebo (a known limitation).
4. **How do you get IMU noise from a datasheet?** Noise per sample = noise density × √(sample rate). Gyro: 0.014 °/s/√Hz × 10 = 0.14 °/s = 0.0024 rad/s.
5. **Why is the ultrasonic a LiDAR?** Fortress has no sonar sensor. A 5 × 3 ray fan covers the beam cone, and taking the closest ray imitates the first echo of a real sonar.
6. **Why did you need `ignition_frame_id`?** URDF→SDF merges fixed-joint links into one body, so Gazebo would label data with its own scoped names. The tag makes the frame_id match the TF tree.
7. **Is the odometry realistic right now?** No. DiffDrive's odometry is perfect, and that's stated. Phase 1 replaces it with my own noisy odometry from the wheel angles, fused with the IMU in an EKF. Ground truth is kept separate, for evaluation only.
8. **Why does the inertia matter if Gazebo ignores visuals?** Physics uses mass and inertia. Wrong values (for example the default 1 kg·m² on a small wheel) cause jitter, wheel slip or a robot that can't turn properly. Links without an inertial are dropped entirely.

**Live-change ideas:**
- **Lower the LiDAR to `lidar.height: 0.10`** in `robot.yaml` and rebuild. The scan plane now hits the 0.12 m box, so the LiDAR sees it and the ultrasonic demo loses its point. The LiDAR visual (from the chassis top to the scan plane) would get a negative length, because 0.10 is below the 0.19 m chassis top. So the visual expression would need changing too, which shows why a sensor's placement has to fit the body.
- **Ultrasonic cone:**
  - Set `ultrasonic.cone: 0.26` (±7.5°). The side reach drops and the front sensors no longer see the walls at about 3.2 m.
  - Set `cone_down: 0.05`. The floor hits at about 1.5 m come back, which is exactly the bug from §6.
- **Wheel separation, `wheel.separation: 0.40`:** the DiffDrive `wheel_separation` updates automatically from the same YAML. For the same wheel speeds the robot turns faster (ω = Δv/b). Any odometry node must use the same value; it will read it from YAML.
- **Overlap or robot width:** changing `chassis.width` changes the coverage lane count. The coverage planner will read the robot width from its YAML (see `05a_coverage_math.md`).
