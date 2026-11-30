# Runs: task_a_run12, task_a_run13, task_a_run14

| Metric | task_a_run12 | task_a_run13 | task_a_run14 | Mean | Std (n-1) | Min-max |
|---|---|---|---|---|---|---|
| Mission time (s) | 201.600 | 202.400 | 200.201 | 201.400 | 1.113 | 200.201-202.400 |
| Path length (m) | 35.715 | 35.877 | 35.722 | 35.771 | 0.092 | 35.715-35.877 |
| Closest approach (m) | 0.170 | 0.103 | 0.118 | 0.130 | 0.035 | 0.103-0.170 |
| Near-miss episodes | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Collision episodes | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Safety stop episodes | 0 | 0 | 0 | 0.000 | 0.000 | 0.000-0.000 |
| Dynamic waits (WAIT_DYNAMIC) | 5 | 2 | 0 | 2.333 | 2.517 | 0.000-5.000 |
| Time waiting (s) | 3.958 | 4.501 | 0.000 | 2.820 | 2.457 | 0.000-4.501 |
| Waypoints reached | 4 | 4 | 4 | 4.000 | 0.000 | 4.000-4.000 |
| Waypoint error mean (m) | 0.097 | 0.074 | 0.068 | 0.080 | 0.016 | 0.068-0.097 |
| Waypoint error max (m) | 0.144 | 0.134 | 0.092 | 0.123 | 0.028 | 0.092-0.144 |
| Wheel final error (m) | 1.176 | 2.429 | 1.099 | 1.568 | 0.747 | 1.099-2.429 |
| Wheel final heading error (deg) | 28.900 | 34.887 | 24.780 | 29.523 | 5.082 | 24.780-34.887 |
| EKF final error (m) | 0.065 | 0.132 | 0.138 | 0.112 | 0.040 | 0.065-0.138 |
| EKF final heading error (deg) | 0.590 | 1.833 | 0.831 | 1.085 | 0.659 | 0.590-1.833 |
| AMCL final error (m) | 0.062 | 0.053 | 0.066 | 0.060 | 0.006 | 0.053-0.066 |

Std = sample standard deviation over the runs (n-1). Same definitions as analyze_mission / analyze_odometry / coverage_tracker.
