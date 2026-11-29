# Superseded runs (kept for honesty, not used in the report)

- task_a_run1 (30 Nov): first full Task A run. Mission DONE (A, B, C, Home reached; D skipped
  after 3 attempts). Its clearance numbers are INVALID: the LiDAR saw the robot's own camera mast
  (camera at 0.30 m, mast crossing the 0.25 m LiDAR plane), so min_clearance was 0.000 m in every
  row. Fixed by mounting the camera at 0.22 m. The demo reorder [B, D, C, Home] was also rejected
  (B was already active); fixed to [D, C, Home]. Its EKF drift (2.05 m, 16 deg in 209 s) came
  from an uncompensated gyro bias (~0.0013 rad/s), which led to the bias calibration in
  imu_covariance.
