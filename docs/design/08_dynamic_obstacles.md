# 08 Moving-obstacle prediction (dynamic_obstacle_monitor)

Task A's box drives back and forth across the corridor that leads to room C. It is **blind**:
it does not react to the robot. Nav2 treats every costmap cell as static. It plans through the
gap the box has just left, and then the box comes back into the robot's side. Before this
module, only the safety gate's ultrasonic stop prevented contact (task_a_run4–6: 3 gate stops and
a closest approach of 0.045 m). The brief asks the robot to handle the moving obstacle, so the
robot itself must see the box move and wait for it.

Files: `src/amr_safety/amr_safety/dynamic_obstacles.py` (pure maths, no ROS; tested in
`test/test_dynamic_obstacles.py`) and `dynamic_obstacle_monitor.py` (the node). Its parameters
are in `config/safety.yaml`, section `dynamic_obstacle_monitor`. The gate reacts in
`safety_logic.py` (state `WAIT_DYNAMIC`).

## Concept in simple steps
1. **Find what the map does not explain.** Each LiDAR point is put into the map frame with the
   TF pose *at the scan's own timestamp*. A point is "unexplained" if its map cell and every cell
   within `free_radius` (0.15 m) is known free space. Walls and furniture are explained; the
   box is not (it is not in the saved map, because it is spawned after mapping).
2. **Cluster.** Consecutive unexplained points (scan order, gap < 0.20 m, at least 3 points)
   form one object. Its centroid is one measurement.
3. **Track.** Each centroid is matched to the nearest predicted track position (greedy, within
   0.5 m). Velocity = finite difference, smoothed with alpha 0.4. A track counts as **moving**
   only if all of these hold:
   - it has at least 5 updates;
   - its speed is between 0.10 and 1.0 m/s;
   - it is at least 0.20 m from where it was first seen.
4. **Predict.** For each moving track, simulate 5 s in steps of 0.1 s. The robot drives straight
   ahead at 0.35 m/s, and the obstacle keeps its velocity (a disc of 0.30 + 0.15 m). If the
   robot's footprint ever touches the disc, there is a **conflict**.
5. **Choose: wait, back off or drive on.** First question: would the obstacle hit the robot
   even if it **stood still**? (A disc of `stand_radius` 0.20 m, no margin, over the same 5 s.)
   - No: wait (hold) if there is a conflict, else nothing.
   - Yes: waiting cannot help. This is checked even without a driving-on conflict, because
     Nav2 may itself have stopped the robot in the path. Compare the smallest predicted
     clearance of three choices and take the best (ties: stand still):
     - stand still;
     - **back off**: reverse at `backoff_speed` 0.15 m/s;
     - **drive on** at 0.35 m/s, only if the robot is **in the obstacle's lane** (its centre
       within `lane_half_width` 0.45 m of the obstacle's line of motion).

   Drive on = no hold. Back off = hold plus `/safety/dynamic_backoff`. The gate then replaces
   Nav2's forward or turning command with a slow reverse (state `WAIT_BACKOFF`). The rear
   ultrasonics still guard that reverse.
6. **Release delay.** A hold ends only after 0.5 s without any predicted conflict
   (`HoldFilter`). While the robot turns, its straight-line prediction changes every scan.
   Without the delay, the hold toggled every 0.1–0.4 s (run 11). The back-off has the same
   delay (run 18: it toggled every 0.1–0.2 s without it).
7. **Act.** The node publishes `/safety/dynamic_hold` and `/safety/dynamic_backoff` (Bool) on
   every scan. Both go through a release delay (`HoldFilter`, 0.5 s). A fresh True makes
   the gate block forward motion (`WAIT_DYNAMIC`); turning is still allowed. A value older than
   0.5 s is ignored, so a dead monitor cannot freeze the robot. Hold changes are logged and sent
   to `/mission/events` (`dynamic_hold` / `dynamic_release`), so the metrics logger records them.

## Decisions and why
| Decision | Why | Rejected |
|---|---|---|
| Hold in the safety gate, not in Nav2 | Small and testable. Nav2 keeps its plan and simply resumes when the hold drops. Turning is still allowed | A Nav2 costmap layer for predicted cells (C++ plugin, much more work); pausing the Nav2 goal (cancel/resend churn) |
| Box stays blind; its track is longer (x 9.6–12.9, half period 11 s) | The test must stay a test of the robot. On the old track (x 10.35–12.15, flip every 6 s) the box covered door C's approach almost all the time, so no timing could cross it safely | Making the box stop near the robot ("yield"): that changes the test, not the robot |
| Points checked against the static map, not the costmap | The static map is the "known world". The costmap already contains the box itself | Background subtraction between scans (fails while the robot moves) |
| `min_travel` and `max_speed` on top of `moving_speed` | A corner or door edge seen from a moving robot changes shape, so its centroid jumps a few cm per scan. That gives a large finite-difference speed, but it never goes anywhere. A real object travels | A higher `moving_speed` (would also delay the box detection) |
| Exception = "would be hit standing still" (real radius), not "footprint corner in the padded lane band" | The band includes the 0.15 m safety margin. In run 11 the robot's nose was 2 cm inside it, so the old rule released the hold. The robot drove on and the box hit its side, where no ultrasonic looks | The band rule with a smaller margin (same problem, just later) |
| Constant-velocity prediction over 5 s | The box moves straight at a constant speed between flips. 5 s covers the ~3 s the robot needs to cross the lane, plus margin | A model of the box's reversals (that is knowledge the robot does not have) |
| Precomputed "clear" mask for the map (built once per map) | The per-point check of 7 x 7 cells for 360 points every scan took so much Python CPU that the node's TF listener fell seconds behind, and every pose lookup failed (see "What went wrong") | Checking the cells around each point on every scan |
| No fallback to the latest TF when the scan-time lookup fails | A pose from another moment puts the walls 0.1–1 m off, and they then look like obstacles | `lookup_transform(..., Time())` as a fallback (used in run 9: hold flickered all run) |

## How to run and test
```bash
# unit tests (no ROS needed)
python3 -m pytest src/amr_safety/test/test_dynamic_obstacles.py -q
# in a Task A run (the monitor is started by task_a_waypoints.launch.py)
ros2 topic echo /safety/dynamic_hold
ros2 topic echo /mission/events | grep dynamic
# debug lines every debug_every scans: robot pose, processing time, TF failures, number of
# unexplained points, clusters and tracks (x, y, vx, vy, updates)
grep "debug:" results/<run>/launch.log | tail
```

## What went wrong (and the fix)
1. **run 7: the monitor never held.** TF lookups with a timeout inside the scan callback of a
   single-threaded node never succeeded: the TF messages are handled by the same executor that
   was blocked in the callback. Fix: `TransformListener(..., spin_thread=True)`.
2. **run 9: hold flickered on and off all run, in rooms without the box.** The debug lines showed
   a median of 117 "unexplained" points out of ~300, so the walls themselves looked like
   obstacles. Probes in the scratchpad showed:
   - At rest: 0 of 303 points unexplained, so the map and the scan line up.
   - Raw timestamps: the EKF's odom→base TF is only 0.01 s behind each scan.
   - With the per-scan work running, the newest TF in the node's buffer fell 1–7 s behind.

   So the Python work starved the TF listener thread. The lookup at the scan time failed, and
   the fallback (latest TF) used a pose from seconds earlier. Fix: the precomputed mask (one
   lookup per point), no fallback, and `min_travel` / `max_speed` against the remaining clutter
   tracks.
3. **run 10: almost no scan was processed** (1938 TF failures; processing was 0.5 ms per scan, so
   CPU was no longer the cause). The EKF stamps `odom→base_footprint` with its newest
   measurement time, and that TF for a scan's time arrives a few ms *after* the scan. A
   0.05 s lookup timeout did not cover this. The likely reason: tf2_ros's Python
   `can_transform` waits in a polling loop on the wall clock. Fix: scans wait in a queue and
   are processed oldest first as soon as TF for their own stamp exists (a non-blocking lookup on
   every new scan). This adds at most one scan period (0.1 s) of delay. A scan with no TF after
   0.5 s is dropped and counted in `tf_fail`. The mission itself was clean in run 10 (0 stops,
   0 near-misses), but only by luck of timing: the monitor saw nothing.
4. **run 11: the monitor worked, but one collision remained.** There were 11 TF failures in the
   whole run and 0 unexplained points in the rooms. Holds fired only at the box, with the
   right velocity (−0.30 m/s). On the way back from C, the hold was on at t = 176.5 s and off
   0.1 s later: the "in the lane" exception fired because the robot's nose was 2 cm inside the
   padded band. The robot drove on, and at t = 179.8 s the box reached its side (clearance 0;
   the ultrasonics look forward and back, not sideways). Fix: exception 5 above, plus the
   release delay. The logged case is a unit test
   (`test_nose_inside_the_margin_only_is_still_held`).

5. **GIF recordings (30 Nov): two contacts after the box reversed.** In both Task A
   recordings the box had just turned at the east end of its track, near the crossing. The hold
   came on, then the standing-still check released it: its 0.30 m disc sat around the centroid,
   which is on the box's **near face**, so it reached 0.2 m past the real box and touched the
   robot's nose. Fix: `stand_radius` 0.20 m, plus a test from the logged poses.
6. **task_a_run15: head-on contact at door C.** The robot waited in door C, heading south. The
   box came west along the lane, and its predicted path just grazed the robot's nose, even
   standing still. So the exception fired at t = 166.4 s and released the hold, and the robot
   drove into the box (11 collision episodes; the box was pushed off its track, which caused
   more holds). Driving on was clearly worse than stopping, but the rule only asked "is
   standing still safe?". The disc model also calls both choices "contact" there, because a disc
   is a poor shape for a box seen face-on. Fix: the exception needs the robot's *centre* to be
   in the lane (`lane_half_width`) and driving on to keep more clearance than stopping. The
   logged poses are a unit test (`test_box_about_to_graze_the_nose_holds_the_robot`).
7. **task_a_run17: the box grazed a waiting robot's nose (4 contact episodes).** Run 16 with
   the rule from 6 was clean (0 collisions, closest 0.171 m). In run 17, **Nav2 itself** had
   stopped the robot below door C, heading north, its nose at the edge of the box's path. Two
   things went wrong:
   - The monitor only asked "would driving on hit?", and that prediction was clear: driving on
     would have crossed before the box arrived. But Nav2 was not driving.
   - Once held, the robot also turned in place (allowed in `WAIT_DYNAMIC`), which swings the
     0.48 m nose and its corners.

   Waiting there cannot help, and driving on was not happening. Only moving back helps. Fix: the
   standing-still check runs even without a driving-on conflict, and the new **back-off**
   choice reverses slowly with no turning (`WAIT_BACKOFF`). Tests:
   `test_nose_parked_in_the_path_backs_off` (logged poses) and
   `test_dynamic_backoff_reverses_and_respects_the_rear_sensors` (gate).

8. **task_a_run18: back-off chatter.** The run was clean (0 collisions, closest 0.064 m), but
   the back-off toggled 19 times, every 0.1–0.2 s near t = 186 s. Each scan of reversing moved
   the robot a few cm, and the standing-still clearance crossed zero again. Fix: the back-off
   uses the same 0.5 s release delay as the hold.

   Runs 12–14 had been clean with the older rules only by timing. Runs 15–18 are superseded;
   the final numbers are runs 19–21.

## Status and next step (to do)
Final runs 19–21: 1, 0 and 1 collision episodes. In both contacts the box reached a robot that
was **backing off**:
- **Run 19:** the box reversed 2 s after the robot started to cross.
- **Run 21:** the box came end-on. Its leading-face centroid is on the box's centre line, so
  the 0.20 m stand disc underestimated its reach by a few cm; the robot reversed 0.42 m and was
  0.5 cm short.

Next iteration:
1. Use `obstacle_radius` (0.30 m) in the standing-still check. With the current decision
   logic, a larger reach leads to an earlier back-off, not to driving on (that needs the robot
   in the lane).
2. Raise `backoff_speed` to 0.25 m/s, in both the monitor and the gate.
3. Re-measure 3 runs.

Longer term:
- Model the box as an oriented rectangle from the LiDAR points.
- Give Nav2 a predicted-obstacle costmap layer, so it does not park the robot at the lane edge.

## Honest limitations
- **The obstacle is a disc** around the centroid of the points the LiDAR sees (its near face).
  This is too big towards the robot and about right along the box's motion. The exception logic
  above is built so that this error leads to holding, not to driving on.
- **Constant velocity.** When the box reverses, the prediction is wrong for a few scans until the
  smoothed velocity turns round.
- **Straight-line robot.** The prediction assumes the robot drives straight on. It is checked
  again every scan, so a turning robot is re-evaluated at 10 Hz.
- **One LiDAR plane** at 0.25 m. Lower moving objects are not tracked (the ultrasonics still stop
  for them).
- **Depends on a good map and good localisation.** A localisation error of more than ~0.1 m makes
  walls look like objects. They are rejected only because they do not travel.
- **Greedy nearest-neighbour matching.** Two objects crossing close together could swap tracks.

## Rebuild from scratch
1. Write `dynamic_obstacles.py`: `Grid` (clear mask), `unexplained_points`, `clusters`,
   `Tracker`, `footprint_hits_disc`, `conflict`, `hold_decision`, `HoldFilter`. Write the tests
   first, including the Task A crossing geometry.
2. Node: subscribe `/map` (transient local) and `/scan`. TF with `spin_thread=True`, lookup at
   the scan stamp. Publish `/safety/dynamic_hold` on every scan.
3. Gate: subscribe the hold. In `decide()`, a fresh hold with forward command → `WAIT_DYNAMIC`
   (vx 0, wz kept).
4. Start the node in `task_a_waypoints.launch.py` with `safety.yaml`.
5. Run Task A headless. Check the debug lines (few unexplained points away from the box) and the
   hold events (only near the box's track).

## Interview questions
- *Why not just let Nav2 replan?* Nav2 replans around where the box **is**, not where it **will
  be**. When the box is moving towards the gap Nav2 picked, the plan is already wrong.
- *Why stop forward motion only?* Turning in place does not move the footprint into the box's
  lane, and it lets the controller keep its heading ready.
- *What if the monitor crashes?* The gate ignores a hold older than 0.5 s, so the robot is not
  frozen. It is no longer protected against the timing problem, but the ultrasonic stop remains.
- *How would you do this on a real robot?* The same pipeline, but with a proper multi-target
  tracker (Kalman filter per track, Hungarian matching) and a predicted-obstacle costmap layer,
  so the planner itself avoids future positions.
