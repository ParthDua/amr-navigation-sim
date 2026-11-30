# Odometry summary: task_a_run20

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2066 | 36.21 | 1.659 | 29.50 | 0.803 | 1.661 | 4.58 % |
| EKF (wheel + IMU) | 2066 | 36.21 | 0.111 | 0.79 | 0.060 | 0.139 | 0.31 % |
| AMCL (map frame) | 1253 | 36.21 | 0.066 | 4.61 | 0.171 | 0.477 | 0.18 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
