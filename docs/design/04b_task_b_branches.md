# 04b Task B: branching-corridor mission (py_trees behaviour tree)

## Concept in simple steps
1. **A behaviour tree (BT) is a tree of small tasks that is "ticked" again and again** (here
   every 200 ms). Each tick, a node does a bit of work and answers with one of three statuses:
   **SUCCESS** (done), **FAILURE** (could not do it) or **RUNNING** (still working, tick me again).
2. **Leaves do the work.** Here: send a NavigateToPose goal to Nav2, read the LiDAR, write a
   report. **Composites decide the order:**
   - **Sequence** = "do all of these in order". It fails as soon as one child fails.
   - **Selector** = "try these in order until one works". It succeeds as soon as one child
     succeeds; it only tries child 2 if child 1 failed.
   - **memory=True**: a child that already finished is not re-run on the next tick; the
     composite carries on from the child that is RUNNING. Without memory, the robot would re-send
     "go to the junction" on every tick.
3. **Decorators wrap one child and change its result:** `Timeout` turns a child that runs too
   long into FAILURE; `FailureIsSuccess` turns FAILURE into SUCCESS (so a skipped branch does not
   fail the whole mission); `OneShot` runs its child to completion once and then keeps that result.
4. **The mission:** wait until Nav2 is active, then for each branch B1..B4 in config order:
   drive to the branch junction on the main corridor, drive to the branch end, classify the end
   from the LiDAR (dead end or open room), drive back to the junction. If any of that fails
   (the blocked branch B3), report the branch as skipped and return to the corridor. Then go Home
   and report the result.
5. **Two levels of recovery.** Nav2 has its own internal BT (replan, clear costmaps, spin, back up,
   wait). Only when Nav2 has given up does the mission tree see FAILURE and switch to its own
   recovery: skip the branch.

## The tree (exactly what `build_tree()` in branch_mission.py builds)
```
Once                                OneShot(policy=ON_COMPLETION)
└── BranchMission                   Sequence(memory=True)
    ├── WaitForNav2                 custom: /bt_navigator/get_state == "active"
    ├── Explore B1                  Selector(memory=True)        (one per branch, B1..B4)
    │   ├── Visit B1                Sequence(memory=True)
    │   │   ├── Nav: B1 junction            FromConstant NavigateToPose (junction x,y, GOAL yaw)
    │   │   ├── Timeout B1                  Timeout(duration=branch_timeout)
    │   │   │   └── Nav: B1 goal            FromConstant NavigateToPose (branch end)
    │   │   ├── Classify B1 end             custom: LiDAR front/left/right -> dead_end | open_end
    │   │   └── Nav: back to B1 junction    FromConstant NavigateToPose (junction, JUNCTION yaw)
    │   └── Recover B1              FailureIsSuccess
    │       └── Skip B1             Sequence(memory=True)
    │           ├── Report B1 skipped       custom: record + emit "branch_skipped"
    │           └── Nav: return to corridor at B1   NavigateToPose (junction)
    ├── Explore B2 ...  Explore B3 ...  Explore B4 ...
    ├── Nav: Home                   FromConstant NavigateToPose (home)
    └── Report mission done         custom: emit "mission_done" with all results
```
Note the junction yaw: going *in*, the junction goal uses the branch goal's yaw (face into the
branch); coming *back*, it uses the junction yaw from the config (3.1416 = face west, towards
Home).

## Decisions and why
| Decision | Why | Rejected |
|---|---|---|
| Mission logic as a **py_trees** tree in Python, Nav2 used only through NavigateToPose | The brief asks for a behaviour-tree mission; py_trees keeps it in Python (Parth's language for the project) and each mission step is a readable node; Nav2's own BT stays the default and handles low-level recovery | Writing a custom Nav2 BT XML + C++ BT nodes (C++, harder to change live); a plain state machine (works, but not a BT) |
| `memory=True` on every Sequence/Selector | The robot must not re-send goals that already succeeded; the tree resumes at the RUNNING child | Memoryless composites (re-tick from the start each tick) |
| Per-branch **Selector[Visit, Recover]** | Natural "try, else fall back" shape: one failing branch does not stop the others | One big Sequence (first blocked branch would fail the whole mission) |
| **FailureIsSuccess** around Recover | Even if the return-to-corridor goal fails, the mission continues with the next branch; the skip is already reported | Letting a recovery failure abort the mission |
| **Timeout** decorator only around the branch-goal navigation (branch_timeout 60 s) | A guard in case Nav2 keeps trying for a long time; the junction and return goals are short and reliable | No timeout (mission could hang); a timeout around the whole Visit |
| **OneShot** root (ON_COMPLETION) | `tick_tock` keeps ticking forever; without OneShot the finished Sequence would start the whole mission again | Stopping the tick loop by hand |
| Dead-end check from the **live LiDAR** at the branch goal (front < 1.3 m AND left < 0.9 m AND right < 0.9 m) | The robot finds out what the branch is from its sensor, not from prior knowledge | Looking it up in the map or the world file (that would be "knowing the answer"); `branch_expected` in the YAML is only compared in the final report |
| Blocked branch detected by **Nav2 failing**, not by a custom check | Nav2 already knows: no path exists through the blocker, and its own recoveries have been tried | A LiDAR "is the branch blocked" rule (duplicates the planner) |
| **WaitForNav2** via the lifecycle GetState service, async | bt_navigator rejects goals until it is active; async call does not block the tick | `BasicNavigator.waitUntilNav2Active()` (hung in testing, see 03_navigation.md) |
| Branch lists as flat number lists in YAML | ROS parameters cannot be lists of dicts | One parameter per branch |

### APIs used (checked against the installed versions, not from memory)
- py_trees 2.x: `py_trees.composites.Sequence(name, memory, children)`,
  `py_trees.composites.Selector(name, memory, children)`,
  `py_trees.decorators.Timeout(name, child, duration)`,
  `py_trees.decorators.FailureIsSuccess(name, child)`,
  `py_trees.decorators.OneShot(name, child, policy=py_trees.common.OneShotPolicy.ON_COMPLETION)`,
  `py_trees.display.unicode_tree(root, show_status=True)`.
- py_trees_ros: `py_trees_ros.action_clients.FromConstant(name, action_type, action_name,
  action_goal)`, `py_trees_ros.trees.BehaviourTree(root)`,
  `.setup(node=node, timeout=15.0)`, `.tick_tock(period_ms=200, post_tick_handler=...)`.
- Custom behaviours subclass `py_trees.behaviour.Behaviour` and implement `update()`.

## Files and parameters
- `src/amr_missions/amr_missions/branch_mission.py`: the tree. Classes `Mission` (shared state:
  node, latest /scan, results, event publisher), `WaitForNav2`, `ClassifyEnd`, `Report`;
  `nav()` builds a FromConstant action-client leaf; `build_tree()`; `main()`.
- `src/amr_missions/config/task_b.yaml` (`branch_mission`):
  - `branch_names: [B1, B2, B3, B4]`
  - `branch_junctions` (x, y, yaw per branch): all on the corridor centreline y = 0 at
    x = 3, 6, 9, 12, yaw 3.1416 (face Home on the way back).
  - `branch_goals`: B1 (3.0, 3.9, 1.5708) end room; B2 (6.0, -3.4, -1.5708) dead end;
    B3 (9.0, 3.4, 1.5708) behind the blocker; B4 (12.0, -3.9, -1.5708) end room.
    The goal yaw faces along the branch, so LiDAR "front" looks at the branch end.
  - `branch_expected: [open_end, dead_end, blocked, open_end]` (report only).
  - `branch_timeout: 60.0` s, `dead_end_front_max: 1.3` m, `dead_end_side_max: 0.9` m,
    `home: [1.0, 0.0, 0.0]`, `tick_ms: 200`.
- `src/amr_bringup/launch/task_b_branches.launch.py`: nav.launch (branches.sdf, spawn (1, 0, 0),
  AMCL on `maps/branches.yaml`) + branch_mission + metrics.launch (`run_name`, default task_b).
  Args: `headless`, `rviz`, `run_name`.
- World: `src/amr_gazebo/worlds/branches.sdf`, see `docs/design/02_worlds.md`. Main corridor
  x 0..14, y -0.9..0.9. B1 north (open, room), B2 south (dead end, 1.6 m wide, closed at
  y = -4.4), B3 north (blocker 1.5 x 0.3 x 0.5 m at y 1.25..1.55 closes it), B4 south (open, room).
- Events on `/mission/events` (std_msgs/String, JSON): `mission_start`, `branch_end`
  (found, front, left, right), `branch_skipped`, `mission_done` (all results + expected).

## How to run and test
```bash
# headless, inside the distrobox, from the repo root (writes results/<run_name>/)
bash scripts/run_headless.sh task_b_branches.launch.py task_b_run1 'mission_done|tree finished' 900
ros2 run amr_evaluation analyze_mission results/task_b_run1
ros2 run amr_evaluation analyze_odometry results/task_b_run1
# with Gazebo GUI and RViz
ros2 launch amr_bringup task_b_branches.launch.py
# watch the mission
ros2 topic echo /mission/events
```
**Reading the tree print.** When the root finishes, the node logs `tree finished: Status.SUCCESS`
and the whole tree with a status per node:
- `[✓]` SUCCESS, `[✕]` FAILURE, `[*]` RUNNING, `[-]` never ticked or reset (INVALID).
- `{-}` is a Sequence, `{o}` a Selector, `-^-` a decorator, `-->` a leaf.
- For a visited branch: `Visit Bx [✓]` and `Recover Bx [-]` (the Selector never needed it).
- For the blocked branch: `Nav: B3 goal [-] -- failed`, `Visit B3 [-]` and `Recover B3 [✓]`.
  (Children are reset after their parent moves on, so the failed Visit shows `[-]` plus the
  leaf's last feedback message "failed".)

## Results (results/task_b_run1, one run, 30 Nov)
From the `EVENT` lines in `launch.log`:

| Branch | Expected | Found | front / left / right (m) | t (s) |
|---|---|---|---|---|
| B1 | open_end | open_end | 0.82 / 1.14 / 1.02 | 23.0 |
| B2 | dead_end | dead_end | 0.84 / 0.75 / 0.79 | 69.4 |
| B3 | blocked | skipped ("navigation to branch goal failed") | - | 130.4 |
| B4 | open_end | open_end | 0.80 / 1.09 / 1.09 | 163.8 |

- `mission_done` at t = 214.8 s, mission time **212.0 s**; tree finished with
  **Status.SUCCESS**. All four branches match `branch_expected`.
- B3: the planner failed immediately ("GridBased failed to generate a valid path to
  (9.00, 3.40)", 14 times in the log); Nav2's own recoveries (clear costmaps, spin, ...) ran,
  then NavigateToPose failed and the Selector switched to Recover B3. The 60 s Timeout did not
  fire ("child finished before timeout triggered").
- `mission_summary.md`: ground-truth path 44.64 m; closest approach (LiDAR points to footprint)
  0.136 m; 0 near-miss episodes (< 0.10 m); 0 collision episodes; minimum ultrasonic range
  0.269 m; 0 safety stops.
- `odometry_summary.md` (final error over 44.64 m): wheel odometry 5.257 m / 50.44 deg
  (11.78 %); EKF (wheel + IMU) 0.069 m / 0.10 deg (0.15 %); AMCL 0.089 m (0.20 %).
- The waypoint table in mission_summary.md is empty: Task B events carry no goal fields.

## What went wrong (and the fix)
- **Dead-end threshold too tight.** In run1, B1's open room gave a right-side distance of
  1.02 m against `dead_end_side_max: 1.0` m: correct, but only 2 cm from being called a dead
  end. After the run the threshold was set to **0.9 m**, midway between the dead end's sides
  (0.75 / 0.79 m) and the rooms' sides (1.02 to 1.14 m). Run1 itself used 1.0 m.
- **Mission restarted after finishing** (found while writing it): `tick_tock` keeps ticking
  and a finished Sequence starts again on the next tick. Fixed with the OneShot root.
- **Goals rejected at start-up**: bt_navigator rejects goals until active. Fixed with the
  WaitForNav2 leaf instead of `waitUntilNav2Active()` (which hung in testing).

## Honest limitations
- One run only; the classification margin was checked on these four branches only.
- The dead-end rule only looks at three 30-degree LiDAR sectors at one pose. A wide dead end
  (sides > 0.9 m) would be called "open"; an open branch with a narrow room would be called
  "dead end".
- "Blocked" is not measured directly: any Nav2 failure to reach the branch end is reported as
  `blocked_or_unreachable`.
- Branch junctions and goals come from the config (designated branches), not from exploring.

## Rebuild from scratch
1. Build the world (02_worlds.md) and its map (03_navigation.md, `build_maps.sh branches`).
2. Write a node that declares the branch parameters and reads them into a list of dicts.
3. Write the custom leaves: WaitForNav2 (async GetState, RUNNING until "active"),
   ClassifyEnd (sector minimum of /scan at 0, +90, -90 degrees), Report (call a function,
   return SUCCESS).
4. `nav(name, x, y, yaw)` = `py_trees_ros.action_clients.FromConstant` with a NavigateToPose goal.
5. `build_tree()`: Sequence root; per branch Selector[Visit Sequence, FailureIsSuccess(Skip
   Sequence)]; Timeout around the branch-goal leaf; Home; final Report; wrap in OneShot.
6. `BehaviourTree(root)`, `setup(node=node, timeout=15)`, `tick_tock(period_ms=200,
   post_tick_handler=...)` that prints `unicode_tree` once when the root finishes; `rclpy.spin`.
7. Launch file: nav.launch with the map + the node with task_b.yaml; run headless; compare the
   `branch_end` events with the expected types.

## Interview questions and live-change ideas
- What is the difference between a Sequence and a Selector? What does `memory=True` change?
- Why is Recover wrapped in FailureIsSuccess? What happens without it if the return goal fails?
- Why does the tree need OneShot when using `tick_tock`?
- Who handles "path blocked" first, Nav2's BT or the mission BT? What did Nav2 try before
  failing B3?
- Why classify the branch end from the LiDAR rather than the map? What would break the rule?
- Why does the goal yaw face along the branch?
- Live change: add a fifth branch (append to the four lists in task_b.yaml); change
  `dead_end_side_max`; reduce `branch_timeout` to 5 s and see the Timeout fire on B1;
  swap the Selector order (Recover first) and explain why every branch is then skipped;
  change the order of `branch_names` to visit B4 first.
