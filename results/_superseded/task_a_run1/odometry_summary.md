# Odometry summary: task_a_run1

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2143 | 35.19 | 2.750 | 29.34 | 1.506 | 2.751 | 7.82 % |
| EKF (wheel + IMU) | 2143 | 35.19 | 2.047 | 16.38 | 0.742 | 2.074 | 5.82 % |
| AMCL (map frame) | 1269 | 35.18 | 0.070 | 10.20 | 0.166 | 0.413 | 0.20 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
