# 03 Navigation: SLAM maps, AMCL, Nav2, sensor layers

## Concept in simple steps
1. **Map once with SLAM.** slam_toolbox turns LiDAR scans plus odometry into an occupancy grid
   while Nav2 drives the robot along a fixed list of "explore" goals through each world.
2. **Save the map in world coordinates.** slam_toolbox's map frame starts at the spawn pose, so
   the saved map's origin is shifted by the spawn pose. After that, map frame = Gazebo world
   frame and every waypoint can be written in world coordinates.
3. **Navigate with AMCL on the saved map.** map_server loads the map; AMCL (a particle filter)
   matches the LiDAR scan against it and publishes `map -> odom`. The EKF still owns
   `odom -> base_footprint`.
4. **Nav2 plans and drives.** NavFn (Dijkstra/A* on the global costmap) makes a path; DWB samples
   (v, w) commands and scores them against the local costmap; the velocity smoother limits
   accelerations. The command then passes through the safety gate.
5. **Three sensors feed the costmaps.** LiDAR (obstacle layer), ultrasonics (range layer: low
   obstacles under the LiDAR plane, near-field), depth camera (voxel layer in the local costmap:
   3D points, so obstacles under the LiDAR plane and overhangs are seen).

## TF tree and data flow
```
map --(AMCL or slam_toolbox)--> odom --(EKF)--> base_footprint --(robot_state_publisher)--> base_link -> sensors
```
- `/scan` comes from scan_relay (which can inject a LiDAR dropout), not straight from the bridge.
- Nav2 navigation_launch.py remaps (checked in
  /opt/ros/humble/share/nav2_bringup/launch/navigation_launch.py): controller publishes
  `cmd_vel_nav`, velocity_smoother turns it into `/cmd_vel`. Then safety_gate -> `/cmd_vel_safe`
  -> bridge -> Gazebo DiffDrive.

## Decisions and why
| Decision | Why | Rejected |
|---|---|---|
| slam_toolbox online_async for mapping, AMCL for task runs | Brief asks for SLAM then localisation on the map; AMCL is the standard Nav2 localiser, and a fixed map makes runs repeatable | Running SLAM during every task (map changes between runs, harder to compare) |
| Automatic explore route (`amr_missions/explore.py`, goals in `amr_bringup/config/worlds.yaml`) | Maps can be rebuilt headless with one command; no manual teleop | Teleop mapping (not reproducible); frontier exploration (more code, P2) |
| Fixed 30 x 20 m global costmap during mapping only (`params/nav2_mapping_overrides.yaml`) | With the static layer the global costmap is only as large as the map built so far, so goals in unseen rooms were "off the global costmap" | Many intermediate "visibility" goals (fragile) |
| Map origin shifted by spawn (scripts/save_map.py) | Map frame = world frame, so waypoints, ground truth and AMCL compare directly | Converting every waypoint by hand |
| Rectangular footprint x -0.12..0.48, y +-0.25 (+0.02 padding) | base_footprint is on the drive axle; the body is mostly ahead of it, so a circle would be far too large or too small | Circular robot_radius |
| DWB, max 0.4 m/s, 1.0 rad/s | Inside the DiffDrive limits (0.5 m/s, 1.0 m/s^2) with margin; DWB was already tuned in my earlier maze project | MPPI / RPP (new tuning effort) |
| Inflation radius 0.45 m, cost_scaling 4.0 | Keeps the path in the middle of 1.4 m doors and the 1.9 m corridor | Bigger radius closes the doors |
| Range layer (`nav2_costmap_2d::RangeSensorLayer`) in both costmaps, `input_sensor_type: VARIABLE` | Ultrasonics in the costmap is required; VARIABLE / FIXED / ALL are the only valid values (found in the strings of /opt/ros/humble/lib/liblayers.so; `ULTRASOUND` crashed the layer) | Converting ranges to fake LaserScans |
| Voxel layer on the depth points in the local costmap, min_obstacle_height 0.05 m | The depth-camera function: sees the 0.12 m low box that is below the LiDAR plane (0.25 m) | Depth in the global costmap (no need; slow) |

## Files and parameters
- `src/amr_navigation/params/nav2.yaml`: all Nav2 servers. Started from Humble's
  `nav2_bringup/params/nav2_params.yaml`, so every name is from the installed file.
- `src/amr_navigation/params/nav2_mapping_overrides.yaml`: merged on top for mapping runs.
- `src/amr_navigation/params/slam.yaml`: copy of slam_toolbox's online_async defaults with
  use_sim_time, laser range 0.12-12 m, minimum travel 0.3 m.
- `src/amr_navigation/maps/{rooms,branches,coverage}.{pgm,yaml}`: saved maps (world frame).
- `src/amr_bringup/launch/nav.launch.py`: base stack + (slam_toolbox | map_server + AMCL) + Nav2.
  Args: world, headless, x, y, yaw, slam, map, safety, rviz, nav2_params.
- `src/amr_bringup/launch/mapping.launch.py`: nav.launch with slam true + explore node.
- `src/amr_bringup/config/worlds.yaml`: per world: sdf, map file, spawn pose, explore goals.
- `scripts/build_maps.sh <worlds>`: map, save and stop, one world after another (flock: one copy).
- `scripts/save_map.py <world>`: map_saver_cli (save_map_timeout 10 s, 3 tries), then origin shift.

## How to run and test
```bash
# rebuild all maps (inside the distrobox, repo root, after colcon build)
bash scripts/build_maps.sh rooms branches coverage
# navigate on a saved map with RViz
ros2 launch amr_bringup nav.launch.py world:=rooms.sdf map:=$PWD/src/amr_navigation/maps/rooms.yaml rviz:=true
```
Check: `ros2 run tf2_tools view_frames` shows map -> odom -> base_footprint with one publisher
per edge; RViz "2D Goal Pose" reaches a goal in each room.

## What went wrong (and the fix)
- `RangeSensorLayer input_sensor_type: ULTRASOUND` is not valid in Humble -> `VARIABLE`.
- slam_toolbox warned that min_laser_range was below the sensor's -> 0.12 m.
- `BasicNavigator.waitUntilNav2Active()` hung (its lifecycle get_state call timed out) -> explore
  retries the first goal until bt_navigator accepts it.
- Goals in unseen rooms: "goal off the global costmap" -> fixed-size mapping costmap.
- map_saver_cli "Failed to spin map subscription" (2 s default timeout) -> 10 s, 3 retries.
- A launch argument called `params_file` in nav.launch.py leaked into safety.launch.py (launch
  configurations are global in Humble) -> unique names per package.
- Three mapping loops ran at once after a host-side stop did not reach the container; two sims on
  one ROS domain gave TF extrapolation errors -> kill in-container PIDs; flock in build_maps.sh.
- The moving box would be mapped as a wall -> it is a separate model spawned only by Task A.

- **Speckles in the global costmap (found in the RViz check, 30 Nov; not changed).** The range
  layer marks cells along the whole ultrasonic arc (30 deg cone, `inflate_cone: 1.0`) at the
  measured distance. When a wall is seen at an angle, part of that arc lands on open floor. The
  global costmap is not rolling, so these marks stay until a later cone happens to clear them.
  A/B test, Task C (probe on `/global_costmap/costmap`: lethal cells more than 0.15 m from any
  mapped obstacle):
  - With the range layer: 28 cells at 20 s, growing to 214 by the end, in a band 0.2–0.4 m
    from the side walls.
  - Without it in the global costmap: 0 most of the time; a few transient marks cleared
    within 10 s.

  Mission effect: none measurable (lanes 4/4, reachable coverage 90.4 vs 90.7 %; the lane-end
  "Collision Ahead" refusals happened in both). Fix if needed: keep the range layer only in the
  rolling local costmap, where marks are fresh and the gate already acts on the ranges, or
  narrow `inflate_cone`. The final runs keep the measured configuration.

## Rebuild from scratch
1. Copy `nav2_params.yaml` from nav2_bringup; set frames to base_footprint, odom topic to
   `/odometry/filtered`, the footprint, speeds; add the range layer to both costmaps and the voxel
   layer to the local costmap.
2. Copy slam_toolbox's `mapper_params_online_async.yaml`; set use_sim_time and laser ranges.
3. Write nav.launch.py: include base.launch.py, then either slam_toolbox's online_async_launch.py
   or map_server + amcl + a lifecycle_manager, then nav2_bringup's navigation_launch.py.
4. Write the explore node (BasicNavigator.goToPose per goal) and mapping.launch.py.
5. Run build_maps.sh; check the PGM images; commit the maps.

## Interview questions and live-change ideas
- Why does AMCL publish map->odom and not map->base_footprint? (TF tree must stay a tree; the EKF
  already owns odom->base_footprint; AMCL corrects the drift of odom.)
- What happens if inflation_radius is larger than half the door width minus the footprint?
- Why is the voxel layer only in the local costmap?
- How does clear_on_max_reading change the range layer's behaviour?
- Why do ultrasonic marks pile up in the global costmap but not in the local one?
- Live change: raise `max_vel_x` to 0.5, or change `xy_goal_tolerance`, and re-run Task A.
