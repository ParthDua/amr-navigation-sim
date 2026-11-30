# Odometry summary: task_a_run18

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2494 | 39.25 | 4.057 | 33.49 | 1.392 | 4.082 | 10.33 % |
| EKF (wheel + IMU) | 2494 | 39.25 | 0.225 | 1.13 | 0.074 | 0.228 | 0.57 % |
| AMCL (map frame) | 1427 | 39.21 | 0.070 | 9.94 | 0.173 | 0.445 | 0.18 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
