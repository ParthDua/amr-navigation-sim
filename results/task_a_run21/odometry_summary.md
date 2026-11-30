# Odometry summary: task_a_run21

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2258 | 38.33 | 4.302 | 49.26 | 1.458 | 4.303 | 11.22 % |
| EKF (wheel + IMU) | 2258 | 38.33 | 0.092 | 0.57 | 0.065 | 0.114 | 0.24 % |
| AMCL (map frame) | 1381 | 38.28 | 0.075 | 12.48 | 0.167 | 0.452 | 0.20 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
