# 04 Task A: multi-waypoint navigation (waypoint manager)

## Concept in simple steps
1. **A queue of named goals.** Waypoints A, B, C and Home come from a YAML file. The manager keeps
   a queue of the *remaining* waypoints. It pops the first one, and that one becomes *active*.
2. **One Nav2 goal per waypoint.** The active waypoint is sent as a `NavigateToPose` action goal.
   Nav2 plans, drives and avoids obstacles. The manager only sequences goals and judges results.
3. **Failure goes through a policy.** If Nav2 aborts, or the goal takes longer than
   `goal_timeout`, the blocked-waypoint policy decides: `retry`, `skip` or `abort`.
4. **The queue can change while driving.** Services add, remove, reorder and list waypoints at
   runtime. Changes act on the remaining queue, so the active goal is not disturbed. Home always
   stays last.
5. **Everything is reported.** Each step is published as JSON on `/mission/events` and logged.
   The metrics logger (amr_evaluation) records these events next to the trajectory.

## Decisions and why
| Decision | Why | Rejected |
|---|---|---|
| Own `ActionClient` for `navigate_to_pose` | Every state is visible (accepted, rejected, result status), so the policy can react per attempt | `BasicNavigator` (hid a hang in `waitUntilNav2Active`, see 03); Nav2 `waypoint_follower` (no per-waypoint retry/skip policy, no runtime reorder) |
| Pure-Python queue + policy in `waypoint_logic.py` | Testable with pytest without ROS (7 tests); easy to explain | Logic inside the node |
| Policy `retry` with `max_retries: 2` by default | A temporary blockage (the moving box, a recovery spin) often clears; after 3 attempts give up and keep the mission going | `abort` as default (one bad goal kills the whole mission) |
| A goal rejected by bt_navigator is resent after 2 s and does **not** count as an attempt | bt_navigator rejects goals until it is active; that is start-up, not a blocked waypoint | Counting it (the first waypoint could be "skipped" before Nav2 even started) |
| Home kept last in the queue (`_keep_home_last` after every reorder; `add` inserts before Home) | The brief's mission ends at Home; runtime changes must not move Home into the middle | Letting the caller manage it |
| Reorder must be a permutation of the **remaining** names | Clear rule; rejects typos and duplicates instead of guessing | Partial reorders |
| Removing the active waypoint cancels its Nav2 goal | The user means "stop going there" | Only allowing removal of queued ones |
| Moving box is a separate model (`amr_gazebo/models/moving_box.sdf`), spawned by the Task A launch 5 s after start | The SLAM map of rooms.sdf must not contain it, or the static map would keep a phantom box where it started | Box inside rooms.sdf |
| Box driven by Gazebo's `VelocityControl` system + a small ROS node (`moving_obstacle`) | Simple, reproducible oscillation (x 9.6 <-> 12.9 at y 3.0, 0.3 m/s, flips every 11 s; first version 10.35-12.15 / 6 s), crossing the route to room C. The box is blind; the robot predicts it (`dynamic_obstacle_monitor`, design doc 08) | Scripted trajectory plugins (more config, nothing gained) |
| Runtime changes shown by a scripted node (`task_a_demo`) | Same calls every run, so the demo and results are reproducible; the same calls can be typed by hand | Typing service calls during the video only |
| Unreachable waypoint D at (6.75, -1.0), behind the corridor's south wall | Exercises the blocked policy on every run (D can never succeed) | Waiting for a random blockage |

## Files and parameters
- `src/amr_missions/amr_missions/waypoint_manager.py`: the node. Services `/waypoints/add`,
  `/waypoints/remove`, `/waypoints/reorder`, `/waypoints/list`, `/mission/start`,
  `/mission/cancel` (std_srvs/Trigger). A 5 Hz timer (`tick`) drives the state machine
  IDLE -> RUNNING -> DONE / ABORTED / CANCELLED.
- `src/amr_missions/amr_missions/waypoint_logic.py`: `Waypoint`, `decide_after_failure`,
  `WaypointQueue`. Tests: `src/amr_missions/test/test_waypoint_logic.py`.
- `src/amr_missions/amr_missions/task_a_demo.py`: at 20 s adds D, at 25 s reorders, lists after each.
- `src/amr_missions/amr_missions/moving_obstacle.py`: publishes `/moving_box/cmd_vel`.
- `src/amr_interfaces/msg/Waypoint.msg` (name, x, y, yaw) and `srv/{Add,Remove,Reorder,List}Waypoints.srv`.
- `src/amr_missions/config/waypoints_rooms.yaml`: A (2.25, 4.0, 1.5708), B (6.75, 4.0, 0),
  C (11.25, 4.0, 3.1416), Home (1.0, 1.0, 0). Map frame = Gazebo world frame (see 03).
- `src/amr_missions/config/task_a.yaml`:
  - waypoint_manager: `blocked_policy: retry`, `max_retries: 2` (extra attempts, so 3 in total),
    `goal_timeout: 90.0` s, `retry_wait: 2.0` s, `return_home: true`, `home_name: Home`,
    `autostart: true`, `frame_id: map`.
  - moving_obstacle: `speed: 0.3`, `half_period: 6.0`, `axis: x`, `start_delay: 0.0`.
  - task_a_demo: `add_at: 20.0`, `reorder_at: 25.0`, `blocked_name: D`,
    `blocked_xy: [6.75, -1.0]`, `reorder: [D, C, Home]` (the remaining queue only: B is already active at 25 s).
- `src/amr_bringup/launch/task_a_waypoints.launch.py`: nav.launch (rooms.sdf, AMCL on
  maps/rooms.yaml, spawn (1, 1, 0)); after 5 s spawns moving_box at (9.6, 3.0, 0.25) and a
  bridge `/model/moving_box/cmd_vel` (ROS -> Gazebo only, remapped to `/moving_box/cmd_vel` on
  the ROS side); moving_obstacle; waypoint_manager; task_a_demo (arg `demo`, default true);
  metrics.launch (arg `run_name`).

### The blocked policy in detail (`decide_after_failure(policy, attempts, max_retries)`)
- `abort` -> always `abort`: the mission ends with outcome ABORTED.
- `retry` -> `retry` while `attempts <= max_retries`, then `skip`. With max_retries 2: attempt 1
  fails -> retry, attempt 2 fails -> retry, attempt 3 fails -> skip.
- `skip` -> `skip` at once.
- A failure is: Nav2 result ABORTED (reason `nav2_aborted`), or CANCELED after our own
  `goal_timeout` (reason `timeout_or_cancel`). Retries wait `retry_wait` seconds.

### Events on /mission/events (std_msgs/String, JSON; each has `event` and sim time `t`)
`mission_start` (waypoints, policy), `goal_sent` (name, goal, attempt),
`waypoint_failed_attempt` (name, attempt, reason, action), `waypoint_result` (name, goal,
outcome reached/skipped/aborted, attempts, mission_time_at_result), `waypoints_changed` (op, ok,
queue), `mission_done` (outcome, reached, skipped, mission_time). The mission clock starts when
the first goal is sent.

## How to run and test
```bash
# headless, inside the distrobox from the repo root (results/<run_name>/...)
bash scripts/run_headless.sh task_a_waypoints.launch.py task_a_runN mission_done 900
ros2 run amr_evaluation analyze_mission results/task_a_runN
ros2 run amr_evaluation analyze_odometry results/task_a_runN

# with Gazebo GUI + RViz
ros2 launch amr_bringup task_a_waypoints.launch.py
# without the scripted add/reorder (then try the calls below by hand)
ros2 launch amr_bringup task_a_waypoints.launch.py demo:=false

# unit tests (no ROS needed for the logic)
python3 -m pytest src/amr_missions/test/test_waypoint_logic.py -q
```
Service calls by hand (field names from `src/amr_interfaces`):
```bash
ros2 service call /waypoints/list amr_interfaces/srv/ListWaypoints {}
ros2 service call /waypoints/add amr_interfaces/srv/AddWaypoint "{waypoint: {name: E, x: 4.0, y: 1.4, yaw: 0.0}, index: -1}"
ros2 service call /waypoints/remove amr_interfaces/srv/RemoveWaypoint "{name: E}"
ros2 service call /waypoints/reorder amr_interfaces/srv/ReorderWaypoints "{order: [C, B, Home]}"
ros2 service call /mission/cancel std_srvs/srv/Trigger {}
ros2 service call /mission/start std_srvs/srv/Trigger {}
ros2 topic echo /mission/events
```
`index: -1` (or past the end) appends before Home. The reorder list must name exactly the
remaining waypoints (see `/waypoints/list`), else it is rejected with a message.

## Results

**Final (3 runs with the final moving-box rules, `results/summary_task_a.md`):** task_a_run19–21.
Every run DONE (A, B, C, Home reached; D skipped). 226.8 ± 26.6 s; reached-waypoint error mean
0.066 ± 0.012 m (max 0.136 m). **1, 0 and 1 collision episodes** with the moving box: in both, the
box reached a robot that was backing off (details: design doc 08, and the report). The robot
waited or backed off 12, 2 and 11 times (17.4 s on average). EKF final error 0.141 m on
average, against 3.65 m for the wheel odometry. Runs 12–14 (0 collisions) used an older rule
that was clean only by timing; they are in `results/_superseded/` with the reason.

**Before the prediction** (blind box on the first track, task_a_run4–6,
`results/summary_task_a_before_prediction.md`): 0, 1 and 6 collision episodes. Run 6 took
441 s with 41 gate stops.

Earlier development runs (one run each; files in results/):
| | run2 | run3 |
|---|---|---|
| Config | camera fix + demo fix, **no** gyro bias calibration | + gyro bias calibration |
| Mission time | 203.0 s | 197.6 s |
| Ground-truth path | 35.12 m | 35.10 m |
| Reached | A, B, C, Home | A, B, C, Home |
| D (unreachable) | skipped after 3 attempts | skipped after 3 attempts (failed at t 70.1, 95.0, 120.8 s, all `nav2_aborted`) |
| Reached-waypoint error, mean / max | 0.072 / 0.083 m | 0.077 / 0.113 m |
| Mean heading error (reached) | 11.6 deg | 11.2 deg |
| Closest approach (LiDAR to footprint) | 0.001 m | 0.091 m |
| Near-miss (< 0.10 m) / collision (< 0.02 m) episodes | 2 / 1 | 1 / 0 |
| Safety stops (STOP_FRONT) | 2, 1.1 s | 2, 0.4 s |
| Final error wheel / EKF / AMCL | 2.055 / 0.172 / 0.064 m | 1.429 / 0.044 / 0.050 m |
| Final yaw error wheel / EKF | 24.08 / 1.79 deg | 16.71 / 0.18 deg |

- Runtime changes in run3: add D at t 20.5 s (`added D at position 1`, queue [C, D, Home]);
  reorder at 25.5 s -> [D, C, Home]; both `ok: true`.
- The STOP_FRONT stops (run3 t 122.6 s and 179.5 s) were the safety gate's ultrasonic stop at
  0.25 m: real stops, close to walls (the first one just after D was given up).
- run1 is in `results/_superseded/` and is not used: its clearance was 0.000 m in every row
  because the LiDAR saw the robot's own camera mast; its reorder was rejected; its EKF drift came
  from an uncompensated gyro bias. See `results/_superseded/README.md`.
- Heading error at a waypoint is ~11 deg on average: the goal checker's `yaw_goal_tolerance`
  is 0.25 rad (14 deg), so this is within what Nav2 was asked for.

## What went wrong (and the fix)
- **Reorder rejected (run1).** The demo sent [B, D, C, Home] but B was already active, so it was
  not in the remaining queue -> reorder list in the YAML is [D, C, Home].
- **Clearance 0.000 m everywhere (run1).** The LiDAR saw the camera mast -> camera at 0.22 m (see 01).
- **Mean waypoint error included D (run1).** The "error" of a skipped goal is just where the
  robot gave up -> analysis averages reached waypoints only and lists the others.
- **Shutdown tracebacks.** rclpy raises `ExternalShutdownException` on launch SIGINT -> caught in
  every node's `main()`.
- **Nav2 rejects early goals.** Handled by the resend-without-counting rule.
- **Close pass with the moving box (run2, 0.014 m; up to 6 collision episodes in run 6).** The
  box drives blind (it never stops for the robot) and Nav2's costmaps have no motion
  prediction, so the box can come from behind or the side. The gate stops forward motion only
  for front ranges. Fixed by the robot-side prediction (design doc 08) and a longer box track
  that leaves real gaps at door C.

## Honest limitations
- The moving box ignores the robot. Nav2 still reacts only to where the box *is*. The
  prediction is a separate monitor that holds forward motion (constant-velocity assumption, see 08).
- D is unreachable by design, so every run shows ~70 s spent on D (3 x ~23 s of Nav2 recoveries).
- Waypoint error is measured with ground truth at the event time; three final runs.
- The policy is the same for every waypoint (one parameter), not per waypoint.

## Rebuild from scratch
1. Write `waypoint_logic.py` (dataclass, `decide_after_failure`, `WaypointQueue`) and its tests.
2. Define the interfaces in `amr_interfaces` (msg Waypoint, 4 srv) and build them with
   `rosidl_generate_interfaces`.
3. Write `waypoint_manager.py`: load YAML, `ActionClient(NavigateToPose, 'navigate_to_pose')`,
   a 0.2 s timer state machine, `send_goal_async` -> goal response (rejected -> resend in 2 s,
   attempts unchanged) -> `get_result_async` -> policy; services; `emit()` JSON events.
4. Make `moving_box.sdf` (box + VelocityControl), `moving_obstacle.py`, and spawn + bridge them
   in the launch file after a 5 s timer.
5. Write `task_a_demo.py` and the two YAML files; the launch file includes nav.launch with the
   rooms map and metrics.launch.
6. Run headless, then `analyze_mission` / `analyze_odometry`.

## Interview questions and live-change ideas
- Why is a rejected goal not counted as an attempt? (Rejection means Nav2 is not active yet,
  not that the waypoint is blocked.)
- With `max_retries: 2`, how many times is D tried? (3.) What changes with `blocked_policy: skip`
  or `abort`?
- Why is the box not in rooms.sdf? (It would be baked into the static map as a phantom obstacle.)
- Why can the robot still come close to the box? (No motion prediction; the box does not avoid.)
- How does Home stay last after a reorder or add?
- Live changes: `blocked_policy: abort` in task_a.yaml (mission ends at D with ABORTED);
  `goal_timeout: 15.0` (timeout path, reason `timeout_or_cancel`); add a reachable waypoint by
  hand with `/waypoints/add`; `speed: 0.5` for the box.
