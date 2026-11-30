# 02 - Gazebo worlds (rooms, branches, coverage)

Three worlds, one per task, all in `src/amr_gazebo/worlds/`. They copy the structure of
`corridor.sdf`: same 1 ms physics, the same six world systems (Physics, UserCommands,
SceneBroadcaster, Sensors with ogre2, Imu, Magnetometer), the sun, a ground plane, and
static wall models built from box collision + visual pairs. Only boxes, no meshes, no Fuel
downloads. Each file passes `ign sdf -k` ("Valid.").

## The numbers the worlds are designed around

| Robot fact | Value | What it decides |
|---|---|---|
| Footprint | x -0.12 .. +0.48 m from the axle (base_link), y -0.25 .. +0.25 m | width 0.5 m |
| Turn-in-place sweep | circle of radius 0.54 m around the axle (`sqrt(0.48² + 0.25²)`) | every goal pose has >= 0.54 m clearance |
| LiDAR plane | z = 0.25 m | obstacles must be taller than 0.25 m to be "LiDAR-visible" |
| Ultrasonics | z = 0.08 m | the low box (0.12 m tall) is seen by them but not by the LiDAR |
| Depth camera | z = 0.30 m | also sees the low box (it looks down at the floor) |
| Nav2 inflation | ~0.3-0.4 m | doorways >= 1.2 m, corridors >= 1.6 m |

Walls are 1.0 m tall and 0.1 m thick everywhere. Spawn height is set by the launch file
(`-z 0.02`), so only x, y and yaw are listed below.

How to read a wall line in the SDF: each wall has a comment `x a..b, y c..d`. The box
`<pose>` is the centre `((a+b)/2, (c+d)/2, 0.5)` and the `<size>` is `(b-a, d-c, 1)`.
That is the whole trick for building any of these worlds.

---

## World 1: `rooms.sdf` (Task A, multi-waypoint navigation)

Wall **centrelines** at x = 0, 4.5, 9, 13.5 and y = 0, 2, 6 (each wall sticks out 0.05 m to
both sides of its centreline). So free space is 0.05 m inside each line:

- corridor: x 0.05 .. 13.45, y 0.05 .. 1.95 (1.9 m wide)
- Room A: x 0.05 .. 4.45, Room B: x 4.55 .. 8.95, Room C: x 9.05 .. 13.45; all y 2.05 .. 5.95
  (4.4 x 3.9 m each)
- three doors, 1.4 m wide, in the y = 2 wall: A x 1.55 .. 2.95, B x 6.05 .. 7.45,
  C x 10.55 .. 11.95 (each centred on its room, x = 2.25, 6.75, 11.25)

```
 y
 6.0 +-----------------+-----------------+-----------------+
     |     Room A      |     Room B      |     Room C      |
     |                 |                 |                 |
 4.0 |      A ^        |      B >        |      C <        |
     |                 |                 |                 |
 3.0 |                 |          [L]    |  [M]==>  <==    |   M: moving_box, x 9.6 <-> 12.9
     |                 |       (7.4,3.0) |                 |   L: low_box (0.12 m tall)
 2.0 +------+     +----+-----+     +-----+-----+     +-----+
     |      door A          door B           door C        |
 1.0 | H >                                                 |
     |                [S] (4.5,0.65)                       |   S: static_box (0.6 m tall)
 0.0 +-----------------------------------------------------+
     0    1.55  2.95  4.5  6.05  7.45    9  10.55  11.95  13.5   x
```

### Key poses (rooms)

| Item | Pose / size | Notes |
|---|---|---|
| Home = spawn | (1.0, 1.0), yaw 0 | west end of corridor, 0.95 m from the walls |
| Waypoint A | (2.25, 4.0), yaw 1.5708 (90°) | centre of room A; 1.95 m clearance |
| Waypoint B | (6.75, 4.0), yaw 0 | centre of room B; 0.99 m clearance |
| Waypoint C | (11.25, 4.0), yaw 3.1416 (180°) | centre of room C; 1.95 m clearance |
| `static_box` | centre (4.5, 0.65, 0.3), size 0.4 x 0.4 x 0.6 m, static | in the corridor between door A and door B; occupies y 0.45 .. 0.85 |
| `low_box` | centre (7.4, 3.0, 0.06), size 0.3 x 0.3 x 0.12 m, static | in room B, beside the door B -> B route |
| `moving_box` | start (10.35, 3.0, 0.25), size 0.4 x 0.4 x 0.5 m, mass 5 kg, mu 0.01 | moves along world x only, between x 9.6 and 12.9 at y = 3.0 (spawned at 9.6 by the Task A launch; first version 10.35-12.15, see below) |

The waypoint yaws are a proposal for the waypoint YAML; they are not in the SDF (the SDF
header comment lists the waypoint positions only).

### Why each feature exists

- **Three rooms + doorways**: waypoints A, B, C sit in different rooms, so every leg goes
  room -> door -> corridor -> door -> room. Doors are 1.4 m (>= 1.2 m) so a 0.5 m robot with
  ~0.35 m inflation can still plan through them.
- **`static_box` (static obstacle, LiDAR-visible)**: 0.6 m tall, so the LiDAR (0.25 m)
  sees it and it appears in the map / costmap. It blocks the south part of the corridor;
  the free gap north of it is y 0.85 .. 1.95 = 1.1 m. The A -> B leg must bend around it.
- **`low_box` (low obstacle below the LiDAR plane)**: 0.12 m tall, under the 0.25 m scan
  plane, so the LiDAR and the SLAM map never see it. The ultrasonics (0.08 m) and the depth
  camera do. It is near, not on, the door B -> B route (x = 6.75): its west face is at
  x = 7.25, 0.5 m from the route line and 0.25 m from the robot's side if the robot drives
  exactly on that line. If the robot drifts east, only the range layer / depth layer / safety
  gate can stop it. This is the ultrasonic and depth-camera demo.
- **`moving_box` (dynamic obstacle)**: not static, so physics moves it. The Fortress
  VelocityControl system is attached to the model and listens on the Gazebo topic
  `/model/moving_box/cmd_vel` (`ignition.msgs.Twist`). A ROS node (later) will command
  +0.3 m/s for 11 s, then -0.3 m/s for 11 s: 0.3 x 11 = 3.3 m of travel, from x = 9.6 to
  x = 12.9 and back. (First version: 6 s, x 10.35-12.15. It covered door C's exit almost all
  the time, so no robot could cross safely; it was lengthened for the moving-obstacle
  prediction, design doc 08.) The route from door C (11.25, 2.0) up to waypoint C (11.25, 4.0) crosses
  y = 3.0 at x = 11.25, the middle of that range, so the box crosses the robot's path on the
  B -> C leg (and again on the way back).
  - Low friction (mu = mu2 = 0.01): the ground cannot fight the commanded velocity.
  - Inertia from the box formula: Ixx = Iyy = 5(0.4² + 0.5²)/12 = 0.1708,
    Izz = 5(0.4² + 0.4²)/12 = 0.1333 kg m².
  - The command is in the box's own (body) frame; the box starts at yaw 0, so body x = world x.
  - Between messages the plugin keeps applying the last velocity (0 until the first message).

---

## World 2: `branches.sdf` (Task B, branching-corridor mission)

Here walls sit **just outside** the free space, so the free-space numbers are round:

- main corridor: x 0 .. 14, y -0.9 .. 0.9 (1.8 m wide, 14 m long)
- four branches leave it, alternating north / south, at x = 3, 6, 9, 12

```
 y
 5.0          +--------+
              |   G1   |  B1 end room x 1.9..4.1, y 2.9..4.9
 4.4          |        |          +----+  B3 end (y 4.4)
 2.9          +--+  +--+          | G3 |
                 |B1|             |    |
 1.55            |  |             |####|  branch3_blocker y 1.25..1.55
 0.9  +----------+  +-------------+    +---------------------+
      | H >      J1        J2        J3        J4            |  y = 0 (centreline)
-0.9  +-------------------+    +-------------------+    +----+
                          | B2 |                   | B4 |
-2.9                      |    |              +----+    +----+
                          | G2 |              |     G4       |  B4 end room x 10.9..13.1
-4.4                      +----+ dead end     |              |
-4.9                                          +--------------+
      0          3         6         9         12           14   x
```

### Key poses (branches)

| Branch | Type | Junction (main centreline) | Entrance (opening in main wall) | Free space of branch | Goal (end) point |
|---|---|---|---|---|---|
| Home = spawn | - | - | - | - | (1.0, 0.0), yaw 0 |
| B1 (north) | open, ends in a room | (3.0, 0.0) | (3.0, 0.9) | x 2.3 .. 3.7 (1.4 m), y 0.9 .. 2.9; room x 1.9 .. 4.1, y 2.9 .. 4.9 | (3.0, 3.9), room centre |
| B2 (south) | DEAD END | (6.0, 0.0) | (6.0, -0.9) | x 5.2 .. 6.8 (1.6 m), y -0.9 .. -4.4, closed at y = -4.4 | (6.0, -3.4), 1.0 m before the end wall |
| B3 (north) | BLOCKED near entrance | (9.0, 0.0) | (9.0, 0.9) | x 8.3 .. 9.7 (1.4 m), y 0.9 .. 4.4, closed at y = 4.4 | (9.0, 3.4), behind the blocker: unreachable |
| B4 (south) | open, ends in a room | (12.0, 0.0) | (12.0, -0.9) | x 11.3 .. 12.7 (1.4 m), y -0.9 .. -2.9; room x 10.9 .. 13.1, y -2.9 .. -4.9 | (12.0, -3.9), room centre |

| Obstacle | Pose / size |
|---|---|
| `branch3_blocker` | centre (9.0, 1.4, 0.25), size 1.5 x 0.3 x 0.5 m, static; spans x 8.25 .. 9.75 (0.05 m into each side wall) and y 1.25 .. 1.55 |

Branch lengths (from the main-corridor wall line to the end face): B1 and B4 4.0 m
(2.0 m corridor + 2.0 m room), B2 and B3 3.5 m.

### Why each feature exists

- **B1 and B4, open with a small end room**: normal "go to the end of the branch" goals.
  The 2.2 x 2.0 m room lets the robot turn round at the goal (clearance at the goal is about
  1.0 m, more than the 0.54 m turn sweep) and come back.
- **B2, dead end**: the mission must notice that the branch leads nowhere, reach its end and
  turn back. The whole branch is 1.6 m wide, so the robot can turn in place anywhere in it
  (0.8 m half-width > 0.54 m sweep). The goal is 1.0 m before the end wall so the turn fits
  (clearance there 0.795 m).
- **B3, blocked**: a 0.5 m tall box (LiDAR-visible) fills the branch wall to wall, 0.35 m
  inside the entrance. Nothing can pass, not even a point (checked by a flood fill), so Nav2
  cannot reach G3 and the mission must report "blocked" and move on. The box is 1.5 m long in
  a 1.4 m branch so there is no hairline gap at the walls (static boxes may overlap each
  other; Gazebo does not compute contacts between two static bodies).
- **Main corridor 1.8 m**: wide enough for Nav2 with inflation and for the robot to turn in
  place at each junction (clearance >= 0.895 m at every junction).
- **Branch width 1.4 m (B1, B3, B4)**: as asked by the task spec. That is narrower than the
  1.6 m corridor rule, so Nav2 drives through on high (non-lethal) inflation cost; the robot
  does not need to turn inside these narrow parts (it turns in the end rooms, or at the
  junction for B3).

---

## World 3: `coverage.sdf` (Task C, corridor coverage / cleaning)

- free space: x 0 .. 8, y -1.0 .. +1.0 (exactly 2.0 m wide, 8 m long, closed at both ends)
- walls just outside: north y 1.0 .. 1.1, south y -1.1 .. -1.0, west x -0.1 .. 0, east x 8 .. 8.1

```
 y
 1.0 +-----------------------------------------------+
     |    .  lane 4 (y ~ +0.65)  . . . . . . . . .    |
     |    .  lane 3 (y ~ +0.22)  . . [O] . . . . .    |   O: coverage_obstacle (4.0, 0.25)
 0.0 | H >                                            |
     |    .  lane 2 (y ~ -0.22)  . . . . . . . . .    |
     |    .  lane 1 (y ~ -0.65)  . . . . . . . . .    |
-1.0 +-----------------------------------------------+
     0    1.0 (x_start)          4.0            7.0 (x_end)  8   x
```

### Key poses (coverage)

| Item | Value |
|---|---|
| Corridor free space | x 0 .. 8, y -1.0 .. +1.0 |
| Spawn | (1.0, 0.0), yaw 0 (facing +x, on the centreline) |
| Recommended lane x_start / x_end | 1.0 / 7.0 (1.0 m from each end wall) |
| `coverage_obstacle` | centre (4.0, 0.25, 0.25), size 0.4 x 0.4 x 0.5 m, static; spans x 3.8 .. 4.2, y 0.05 .. 0.45 |

### Lane check (Parth's planner computes this; the numbers here are only the expected result)

- usable band for the robot centre: W - 2c - w = 2.0 - 2(0.10) - 0.5 = 1.3 m (centre y from
  -0.65 to +0.65)
- lane spacing at 10 % overlap: w(1 - o) = 0.5 x 0.9 = 0.45 m
- lanes = ceil(1.3 / 0.45) + 1 = ceil(2.89) + 1 = 4 (>= 3, as the brief asks)
- if the 4 lanes are spread evenly over the 1.3 m band: spacing 1.3 / 3 = 0.433 m, so
  y = -0.65, -0.217, +0.217, +0.65 and the real overlap is (0.5 - 0.433) / 0.5 = 13.3 %
- the obstacle (y 0.05 .. 0.45) sits on lane 3 (y = +0.217, lanes counted from y = -1)

### Why each feature exists

- **Exactly 2.0 m wide**: with the brief's robot width, clearance and overlap this gives
  4 lanes, i.e. at least 3.
- **One obstacle mid-corridor on lane 3**: shows how coverage handles an obstacle (skip,
  detour, and how it lowers coverage %). 0.5 m tall, so the LiDAR sees it.
- **1.0 m free at each end**: lanes run x 1.0 .. 7.0. At a lane end the axle is 1.0 m from the
  end wall, more than the 0.54 m turn sweep, so the robot can turn there.
- **Turning near the side walls**: the outer lanes (|y| = 0.65) are only 0.35 m from the side
  walls, less than the 0.54 m sweep. The robot can still turn there if it turns towards the
  middle of the corridor (the front corners then swing away from the near wall; the highest
  point is a rear corner, 0.277 m from the axle, reaching y = 0.65 + 0.277 = 0.93 < 1.0).
  Turning towards the near wall swings a front corner (0.54 m from the axle) into it.
  The lane-to-lane turn must therefore always go towards the corridor interior.

---

## How the geometry was checked

1. `distrobox enter humble -- ign sdf -k <file>` for each world: "Valid."
2. A throwaway Python script read the collision boxes back out of each SDF, rasterised them
   at 1 cm, and checked: corridor / door / branch widths, room sizes, clearance at every
   spawn, waypoint and goal (>= 0.54 m), that every goal is reachable from Home with the
   robot's half-width as inflation, that B3's goal is NOT reachable (even for a point), that
   the low box is absent at z = 0.25 and the static box present, that the world is closed
   (a flood fill from Home never leaves the walls), and the lane count. All checks passed.

---

## Rebuild from scratch

1. **Copy the template.** Start from `corridor.sdf`: keep the `<physics>` block, the six
   `<plugin>` lines, the sun and the ground plane. Change `<world name=...>`.
2. **Draw the free space on paper first.** Write down, for every corridor, room and branch,
   its x range and y range. Check the widths: corridors >= 1.6 m (1.8-2.0 here), doors
   >= 1.2 m (1.4 here), and every goal >= 0.54 m from all walls.
3. **Turn the free space into wall rectangles.** For each side of the free space, a wall is a
   0.1 m strip just outside it (or centred on a line, as in rooms.sdf). Leave a gap in the
   strip where a door or branch opening is. Let walls overlap at corners so no gaps remain.
4. **Rectangle -> SDF box.** For a wall `x a..b, y c..d`: `<pose>` = `(a+b)/2 (c+d)/2 0.5 0 0 0`,
   `<size>` = `b-a d-c 1`. Put one `<collision>` and one `<visual>` with the same pose and size
   inside a single static model (see the tables below).
5. **Add obstacles** as separate models. A static box sits on the floor when its pose z is
   half its height. The moving box is NOT static, needs `<inertial>` (mass + box inertia),
   low-friction `<surface>`, and the VelocityControl `<plugin>` inside its `<model>`.
6. **Validate** with `ign sdf -k`, then re-measure widths and clearances (by hand or with a
   small script) before running Gazebo.
7. **Spawn** via the launch file arguments `x`, `y`, `yaw` using the spawn poses above.

### Wall tables (exactly as in the SDF)

`rooms.sdf`, model `rooms_walls`:

| wall | x range | y range | SDF pose (x y z) | SDF size (x y z) |
|---|---|---|---|---|
| south | -0.05 .. 13.55 | -0.05 .. 0.05 | 6.75 0 0.5 | 13.6 0.1 1 |
| north | -0.05 .. 13.55 | 5.95 .. 6.05 | 6.75 6 0.5 | 13.6 0.1 1 |
| west | -0.05 .. 0.05 | -0.05 .. 6.05 | 0 3 0.5 | 0.1 6.1 1 |
| east | 13.45 .. 13.55 | -0.05 .. 6.05 | 13.5 3 0.5 | 0.1 6.1 1 |
| div_ab | 4.45 .. 4.55 | 2 .. 6 | 4.5 4 0.5 | 0.1 4 1 |
| div_bc | 8.95 .. 9.05 | 2 .. 6 | 9 4 0.5 | 0.1 4 1 |
| mid_1 | -0.05 .. 1.55 | 1.95 .. 2.05 | 0.75 2 0.5 | 1.6 0.1 1 |
| mid_2 | 2.95 .. 6.05 | 1.95 .. 2.05 | 4.5 2 0.5 | 3.1 0.1 1 |
| mid_3 | 7.45 .. 10.55 | 1.95 .. 2.05 | 9 2 0.5 | 3.1 0.1 1 |
| mid_4 | 11.95 .. 13.55 | 1.95 .. 2.05 | 12.75 2 0.5 | 1.6 0.1 1 |

`branches.sdf`, model `branch_walls`:

| wall | x range | y range | SDF pose (x y z) | SDF size (x y z) |
|---|---|---|---|---|
| main_west | -0.1 .. 0 | -1 .. 1 | -0.05 0 0.5 | 0.1 2 1 |
| main_east | 14 .. 14.1 | -1 .. 1 | 14.05 0 0.5 | 0.1 2 1 |
| main_n1 | -0.1 .. 2.3 | 0.9 .. 1 | 1.1 0.95 0.5 | 2.4 0.1 1 |
| main_n2 | 3.7 .. 8.3 | 0.9 .. 1 | 6 0.95 0.5 | 4.6 0.1 1 |
| main_n3 | 9.7 .. 14.1 | 0.9 .. 1 | 11.9 0.95 0.5 | 4.4 0.1 1 |
| main_s1 | -0.1 .. 5.2 | -1 .. -0.9 | 2.55 -0.95 0.5 | 5.3 0.1 1 |
| main_s2 | 6.8 .. 11.3 | -1 .. -0.9 | 9.05 -0.95 0.5 | 4.5 0.1 1 |
| main_s3 | 12.7 .. 14.1 | -1 .. -0.9 | 13.4 -0.95 0.5 | 1.4 0.1 1 |
| b1_w | 2.2 .. 2.3 | 0.9 .. 2.9 | 2.25 1.9 0.5 | 0.1 2 1 |
| b1_e | 3.7 .. 3.8 | 0.9 .. 2.9 | 3.75 1.9 0.5 | 0.1 2 1 |
| b1_room_s_w | 1.8 .. 2.3 | 2.8 .. 2.9 | 2.05 2.85 0.5 | 0.5 0.1 1 |
| b1_room_s_e | 3.7 .. 4.2 | 2.8 .. 2.9 | 3.95 2.85 0.5 | 0.5 0.1 1 |
| b1_room_w | 1.8 .. 1.9 | 2.8 .. 5 | 1.85 3.9 0.5 | 0.1 2.2 1 |
| b1_room_e | 4.1 .. 4.2 | 2.8 .. 5 | 4.15 3.9 0.5 | 0.1 2.2 1 |
| b1_room_n | 1.8 .. 4.2 | 4.9 .. 5 | 3 4.95 0.5 | 2.4 0.1 1 |
| b2_w | 5.1 .. 5.2 | -4.5 .. -0.9 | 5.15 -2.7 0.5 | 0.1 3.6 1 |
| b2_e | 6.8 .. 6.9 | -4.5 .. -0.9 | 6.85 -2.7 0.5 | 0.1 3.6 1 |
| b2_end | 5.1 .. 6.9 | -4.5 .. -4.4 | 6 -4.45 0.5 | 1.8 0.1 1 |
| b3_w | 8.2 .. 8.3 | 0.9 .. 4.5 | 8.25 2.7 0.5 | 0.1 3.6 1 |
| b3_e | 9.7 .. 9.8 | 0.9 .. 4.5 | 9.75 2.7 0.5 | 0.1 3.6 1 |
| b3_end | 8.2 .. 9.8 | 4.4 .. 4.5 | 9 4.45 0.5 | 1.6 0.1 1 |
| b4_w | 11.2 .. 11.3 | -2.9 .. -0.9 | 11.25 -1.9 0.5 | 0.1 2 1 |
| b4_e | 12.7 .. 12.8 | -2.9 .. -0.9 | 12.75 -1.9 0.5 | 0.1 2 1 |
| b4_room_n_w | 10.8 .. 11.3 | -2.9 .. -2.8 | 11.05 -2.85 0.5 | 0.5 0.1 1 |
| b4_room_n_e | 12.7 .. 13.2 | -2.9 .. -2.8 | 12.95 -2.85 0.5 | 0.5 0.1 1 |
| b4_room_w | 10.8 .. 10.9 | -5 .. -2.8 | 10.85 -3.9 0.5 | 0.1 2.2 1 |
| b4_room_e | 13.1 .. 13.2 | -5 .. -2.8 | 13.15 -3.9 0.5 | 0.1 2.2 1 |
| b4_room_s | 10.8 .. 13.2 | -5 .. -4.9 | 12 -4.95 0.5 | 2.4 0.1 1 |

`coverage.sdf`, model `coverage_walls`:

| wall | x range | y range | SDF pose (x y z) | SDF size (x y z) |
|---|---|---|---|---|
| north | -0.1 .. 8.1 | 1 .. 1.1 | 4 1.05 0.5 | 8.2 0.1 1 |
| south | -0.1 .. 8.1 | -1.1 .. -1 | 4 -1.05 0.5 | 8.2 0.1 1 |
| west | -0.1 .. 0 | -1.1 .. 1.1 | -0.05 0 0.5 | 0.1 2.2 1 |
| east | 8 .. 8.1 | -1.1 .. 1.1 | 8.05 0 0.5 | 0.1 2.2 1 |

### Things not yet tested in a running simulation

- The worlds were validated with `ign sdf -k` and the geometry script only; they have not
  been opened in `ign gazebo` yet.
- VelocityControl: the plugin's option names (`topic`, `initial_linear`, `initial_angular`,
  `link_name`) and its default topic `/model/<model name>/cmd_vel` were read from the
  installed library (ign-gazebo 6.18). That the box really moves at the commanded speed, and
  how much it drifts over many back-and-forth cycles, still has to be checked in Gazebo.
