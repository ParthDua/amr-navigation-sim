# Runs: task_a_run19, task_a_run20, task_a_run21

| Metric | task_a_run19 | task_a_run20 | task_a_run21 | Mean | Std (n-1) | Min-max |
|---|---|---|---|---|---|---|
| Mission time (s) | 255.400 | 202.807 | 222.200 | 226.802 | 26.597 | 202.807-255.400 |
| Path length (m) | 39.589 | 36.211 | 38.328 | 38.043 | 1.707 | 36.211-39.589 |
| Closest approach (m) | 0.000 | 0.078 | 0.005 | 0.028 | 0.043 | 0.000-0.078 |
| Near-miss episodes | 4 | 1 | 2 | 2.333 | 1.528 | 1.000-4.000 |
| Collision episodes | 1 | 0 | 1 | 0.667 | 0.577 | 0.000-1.000 |
| Safety stop episodes | 2 | 1 | 1 | 1.333 | 0.577 | 1.000-2.000 |
| Dynamic waits (WAIT_DYNAMIC or WAIT_BACKOFF) | 12 | 2 | 11 | 8.333 | 5.508 | 2.000-12.000 |
| Time waiting (s) | 32.095 | 1.500 | 18.745 | 17.447 | 15.339 | 1.500-32.095 |
| Waypoints reached | 4 | 4 | 4 | 4.000 | 0.000 | 4.000-4.000 |
| Waypoint error mean (m) | 0.057 | 0.079 | 0.063 | 0.066 | 0.012 | 0.057-0.079 |
| Waypoint error max (m) | 0.116 | 0.136 | 0.091 | 0.114 | 0.023 | 0.091-0.136 |
| Wheel final error (m) | 4.981 | 1.659 | 4.302 | 3.647 | 1.755 | 1.659-4.981 |
| Wheel final heading error (deg) | 49.847 | 29.496 | 49.263 | 42.869 | 11.585 | 29.496-49.847 |
| EKF final error (m) | 0.220 | 0.111 | 0.092 | 0.141 | 0.069 | 0.092-0.220 |
| EKF final heading error (deg) | 1.587 | 0.791 | 0.567 | 0.982 | 0.536 | 0.567-1.587 |
| AMCL final error (m) | 0.072 | 0.066 | 0.075 | 0.071 | 0.004 | 0.066-0.075 |

Std = sample standard deviation over the runs (n-1). Same definitions as analyze_mission / analyze_odometry / coverage_tracker.
