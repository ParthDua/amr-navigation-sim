# Odometry summary: task_a_run16

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2166 | 36.06 | 3.058 | 43.13 | 1.208 | 3.059 | 8.48 % |
| EKF (wheel + IMU) | 2166 | 36.06 | 0.050 | 0.57 | 0.085 | 0.157 | 0.14 % |
| AMCL (map frame) | 1330 | 36.05 | 0.058 | 2.58 | 0.161 | 0.439 | 0.16 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
