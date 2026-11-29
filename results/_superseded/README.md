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
