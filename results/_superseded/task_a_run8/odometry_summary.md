# Odometry summary: task_a_run8

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2061 | 35.74 | 1.664 | 29.51 | 0.812 | 1.666 | 4.66 % |
| EKF (wheel + IMU) | 2061 | 35.74 | 0.080 | 0.21 | 0.078 | 0.119 | 0.22 % |
| AMCL (map frame) | 1254 | 35.74 | 0.044 | 3.17 | 0.170 | 0.442 | 0.12 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
