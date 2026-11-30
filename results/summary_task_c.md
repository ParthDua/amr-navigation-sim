# Runs: task_c_run6, task_c_run7, task_c_run8

| Metric | task_c_run6 | task_c_run7 | task_c_run8 | Mean | Std (n-1) | Min-max |
|---|---|---|---|---|---|---|
| Mission time (s) | 164.249 | 152.830 | 138.376 | 151.818 | 12.966 | 138.376-164.249 |
| Path length (m) | 27.812 | 27.998 | 27.778 | 27.862 | 0.118 | 27.778-27.998 |
| Closest approach (m) | 0.046 | 0.062 | 0.056 | 0.055 | 0.008 | 0.046-0.062 |
| Near-miss episodes | 4 | 6 | 2 | 4.000 | 2.000 | 2.000-6.000 |
| Collision episodes | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Safety stop episodes | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Dynamic waits (WAIT_DYNAMIC) | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Time waiting (s) | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000-0.000 |
| Wheel final error (m) | 1.742 | 0.308 | 0.253 | 0.768 | 0.844 | 0.253-1.742 |
| Wheel final heading error (deg) | 24.053 | 11.602 | 9.012 | 14.889 | 8.041 | 9.012-24.053 |
| EKF final error (m) | 0.094 | 0.193 | 0.146 | 0.144 | 0.050 | 0.094-0.193 |
| EKF final heading error (deg) | 0.676 | 3.019 | 0.974 | 1.557 | 1.276 | 0.676-3.019 |
| AMCL final error (m) | 0.178 | 0.173 | 0.286 | 0.212 | 0.064 | 0.173-0.286 |
| Coverage reachable, all motion (%) | 90.030 | 87.290 | 89.030 | 88.783 | 1.387 | 87.290-90.030 |
| Overlap reachable, all motion (%) | 54.660 | 65.720 | 55.500 | 58.627 | 6.157 | 54.660-65.720 |
| Coverage reachable, lanes only (%) | 79.720 | 75.060 | 79.620 | 78.133 | 2.662 | 75.060-79.720 |
| Overlap reachable, lanes only (%) | 25.510 | 24.940 | 25.470 | 25.307 | 0.318 | 24.940-25.510 |
| Coverage all floor, all motion (%) | 69.960 | 66.820 | 69.140 | 68.640 | 1.629 | 66.820-69.960 |
| Overlap all floor, all motion (%) | 53.510 | 64.230 | 54.240 | 57.327 | 5.990 | 53.510-64.230 |

Std = sample standard deviation over the runs (n-1). Same definitions as analyze_mission / analyze_odometry / coverage_tracker.
