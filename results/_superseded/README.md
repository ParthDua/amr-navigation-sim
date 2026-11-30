# Superseded runs (kept for honesty, not used in the report)

- task_a_run1 (30 Nov): first full Task A run. Mission DONE (A, B, C, Home reached; D skipped
  after 3 attempts). Its clearance numbers are INVALID: the LiDAR saw the robot's own camera mast
  (camera at 0.30 m, mast crossing the 0.25 m LiDAR plane), so min_clearance was 0.000 m in every
  row. Fixed by mounting the camera at 0.22 m. The demo reorder [B, D, C, Home] was also rejected
  (B was already active); fixed to [D, C, Home]. Its EKF drift (2.05 m, 16 deg in 209 s) came
  from an uncompensated gyro bias (~0.0013 rad/s), which led to the bias calibration in
  imu_covariance.
- task_c_run1 (30 Nov): stopped by hand after ~6 min. The corridor measurement was right
  (width 1.999 m for 2.0 m, 4 lanes, offsets 0.35/0.78/1.22/1.65 m from the left wall), but the
  lane change used NavigateToPose: to reach lane 0 (0.35 m from the wall) sideways from the
  centreline, Nav2 turned the robot to FACE the wall; the 0.48 m front overhang cannot fit, the
  front ultrasonics stopped it (STOP_FRONT) and the goal failed after 165 s of recoveries. The
  "obstacle on lane" that followed was the wall, seen from the wrong pose. Fix: lane change =
  spin to face away from the lane, back up onto it, spin (amr_missions/coverage_path.py).
- task_c_run2 (30 Nov): stopped by hand. First try of the spin/backup/spin lane change: every
  /spin and /backup was aborted with "Collision Ahead" because the depth point cloud was in the
  wrong frame (x-forward cloud labelled camera_optical_frame), which put a phantom lethal block
  beside the robot in the local costmap. Detours to a lane point 0.3 m behind the obstacle also
  failed. Fixes: depth sensor frame camera_link; detour via the corridor middle + lane change.
- task_c_run3 (30 Nov): stopped by hand. Depth-frame fix worked (spin and backup ran), but
  (1) the final spin onto lane 0 was refused: with clearance 0.10 m the axle was 0.38 m from the
  wall and the rear corners (0.30 m incl. padding) came within one costmap cell of it; (2) the
  rule "face away from the next lane" made the robot face the WALL when moving from an outer
  lane inwards. Fixes: clearance 0.15 m; always face the corridor middle, drive forward towards
  the middle and back up towards a wall.
- task_c_run4 (30 Nov): first complete Task C run (4 lanes, 3 detours, 145.7 s; reachable
  coverage 86.2%). Several lane-change spins were still refused ("Collision Ahead"). A probe
  (spin, backup 0.57 m, spin at lane 0) captured the local costmap at the refusal: no lethal cell
  under the footprint. The behaviours' collision check simulates simulate_ahead_time (2.0 s) of
  motion; near the end of a 90 deg turn that is ~1.4 rad past the current yaw, i.e. beyond the
  target, where the front overhang would be in the wall. Fix: simulate_ahead_time 0.3 s (same
  probe then succeeded). Tracker stats were the pre-fix version (no lanes-only view).
- task_c_run5 (30 Nov): mission DONE (183.7 s) but lane 0 went wrong: the robot started 1 mm
  off the measured centre line, so "face the middle as seen from the robot" made it face the
  wall and try to drive forward 0.57 m into it (refused by Nav2). The next lane change then
  started from a pose already touching lethal cells. Fix: decide the facing side from the
  TARGET lane (coverage_path.py; new tests).
- task_a_run7 to task_a_run11 (30 Nov): development runs of the moving-obstacle monitor on the
  new, longer box track (x 9.6-12.9). They are kept because they show what happens without
  working prediction:
  - run7: monitor never held (TF lookups blocked in a single-threaded executor). 240.4 s,
    3 collision episodes, 9 gate stops.
  - run8: TF fixed, but no hold was ever triggered. 200.2 s, 0 collisions (timing luck).
  - run9: hold flickered all run: the "latest TF" fallback put the walls in the wrong place.
    2 collision episodes.
  - run10: no fallback, but almost every TF lookup at the scan stamp failed. 200.2 s, 0
    collisions (luck).
  - run11: monitor working, but the "in the lane" exception released a hold too early. 214.4 s,
    1 collision episode (box against the robot's side).
  Details: docs/design/08_dynamic_obstacles.md, "What went wrong".
- task_a_run15 (30 Nov): first run with stand_radius 0.20. 346.0 s, 43 holds, 11 collision
  episodes, 16 safety stops. The robot was waiting in door C when the box's predicted path grazed
  its nose even standing still. The "stopping cannot help" exception released the hold, and the
  robot drove into the box head-on, pushing it off its track. Fixed by the in-lane condition
  and the clearance comparison (design 08, "What went wrong" 6).
- task_a_run16, task_a_run17 (30 Nov): with the in-lane rule. Run 16 clean (211.6 s, 0
  collisions, closest 0.171 m). Run 17: 256.4 s, 4 collision episodes. Nav2 had stopped the
  robot with its nose at the edge of the box's path; the driving-on prediction was clear, so
  there was no action, and the box grazed the waiting robot. Fixed by the back-off choice (design
  08, "What went wrong" 7). Superseded because the final rule differs.
- task_a_run18 (30 Nov): first run with the back-off. 245.5 s, 0 collisions, closest 0.064 m,
  2 gate stops, but the back-off toggled 19 times (every 0.1-0.2 s). Fixed by the release delay
  on the back-off. Superseded because the final rule differs.
- task_a_run12 to task_a_run14 (30 Nov): the first published Task A numbers (201.4 ± 1.1 s,
  0 collisions, closest 0.103 m). Rule at the time: "no hold if standing still would be hit,
  with obstacle_radius 0.30". Clean only by timing: the same rule let the box hit the robot in
  both GIF recordings (box just reversed near the crossing) and in run 15. Superseded by runs
  19-21 with the final rule (in-lane condition, back-off, release delays).
