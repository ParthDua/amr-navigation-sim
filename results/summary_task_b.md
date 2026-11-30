# Runs: task_b_run2, task_b_run3, task_b_run4

| Metric | task_b_run2 | task_b_run3 | task_b_run4 | Mean | Std (n-1) | Min-max |
|---|---|---|---|---|---|---|
| Mission time (s) | 197.402 | 197.601 | 201.600 | 198.868 | 2.368 | 197.402-201.600 |
| Path length (m) | 45.076 | 45.162 | 45.114 | 45.117 | 0.043 | 45.076-45.162 |
| Closest approach (m) | 0.150 | 0.084 | 0.133 | 0.122 | 0.034 | 0.084-0.150 |
| Near-miss episodes | 0 | 1 | 0 | 0.333 | 0.577 | 0.000-1.000 |
| Collision episodes | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Safety stop episodes | 1 | 1 | 1 | 1.000 | 0.000 | 1.000-1.000 |
| Dynamic waits (WAIT_DYNAMIC) | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Time waiting (s) | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000-0.000 |
| Wheel final error (m) | 4.997 | 6.852 | 5.278 | 5.709 | 1.000 | 4.997-6.852 |
| Wheel final heading error (deg) | 39.076 | 51.973 | 50.861 | 47.303 | 7.147 | 39.076-51.973 |
| EKF final error (m) | 0.175 | 0.088 | 0.387 | 0.216 | 0.154 | 0.088-0.387 |
| EKF final heading error (deg) | 1.398 | 0.796 | 3.942 | 2.045 | 1.670 | 0.796-3.942 |
| AMCL final error (m) | 0.079 | 0.081 | 0.098 | 0.086 | 0.010 | 0.079-0.098 |

Std = sample standard deviation over the runs (n-1). Same definitions as analyze_mission / analyze_odometry / coverage_tracker.
