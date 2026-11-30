# Runs: task_a_run4, task_a_run5, task_a_run6

| Metric | task_a_run4 | task_a_run5 | task_a_run6 | Mean | Std (n-1) | Min-max |
|---|---|---|---|---|---|---|
| Mission time (s) | 203.000 | 202.000 | 440.601 | 281.867 | 137.469 | 202.000-440.601 |
| Path length (m) | 36.209 | 36.172 | 28.128 | 33.503 | 4.655 | 28.128-36.209 |
| Closest approach (m) | 0.045 | 0.000 | 0.000 | 0.015 | 0.026 | 0.000-0.045 |
| Near-miss episodes | 1 | 2 | 17 | 6.667 | 8.963 | 1.000-17.000 |
| Collision episodes | 0 | 1 | 6 | 2.333 | 3.215 | 0.000-6.000 |
| Safety stop episodes | 3 | 0 | 41 | 14.667 | 22.855 | 0.000-41.000 |
| Dynamic waits (WAIT_DYNAMIC) | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Time waiting (s) | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000-0.000 |
| Waypoints reached | 4 | 4 | 3 | 3.667 | 0.577 | 3.000-4.000 |
| Waypoint error mean (m) | 0.087 | 0.083 | 0.112 | 0.094 | 0.016 | 0.083-0.112 |
| Waypoint error max (m) | 0.154 | 0.141 | 0.161 | 0.152 | 0.010 | 0.141-0.161 |
| Wheel final error (m) | 2.028 | 4.647 | 2.406 | 3.027 | 1.416 | 2.028-4.647 |
| Wheel final heading error (deg) | 31.507 | 46.398 | 20.895 | 32.933 | 12.811 | 20.895-46.398 |
| EKF final error (m) | 0.244 | 0.672 | 1.534 | 0.817 | 0.657 | 0.244-1.534 |
| EKF final heading error (deg) | 2.257 | 1.467 | 0.590 | 1.438 | 0.834 | 0.590-2.257 |
| AMCL final error (m) | 0.061 | 0.072 | 0.100 | 0.078 | 0.020 | 0.061-0.100 |

Std = sample standard deviation over the runs (n-1). Same definitions as analyze_mission / analyze_odometry / coverage_tracker.
