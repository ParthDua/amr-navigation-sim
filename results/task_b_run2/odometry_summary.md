# Odometry summary: task_b_run2

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2045 | 45.08 | 4.997 | 39.08 | 1.674 | 5.018 | 11.09 % |
| EKF (wheel + IMU) | 2045 | 45.08 | 0.175 | 1.40 | 0.070 | 0.177 | 0.39 % |
| AMCL (map frame) | 1716 | 45.07 | 0.079 | 1.00 | 0.161 | 0.414 | 0.18 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
