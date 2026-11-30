# Odometry summary: task_a_run17

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2598 | 37.85 | 8.231 | 69.12 | 2.430 | 8.233 | 21.74 % |
| EKF (wheel + IMU) | 2598 | 37.85 | 1.112 | 4.22 | 0.481 | 1.120 | 2.94 % |
| AMCL (map frame) | 1488 | 37.80 | 0.064 | 3.70 | 0.195 | 0.818 | 0.17 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
