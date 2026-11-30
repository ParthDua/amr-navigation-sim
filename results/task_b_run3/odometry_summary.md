# Odometry summary: task_b_run3

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2045 | 45.16 | 6.852 | 51.97 | 2.225 | 6.860 | 15.17 % |
| EKF (wheel + IMU) | 2045 | 45.16 | 0.088 | 0.80 | 0.048 | 0.090 | 0.19 % |
| AMCL (map frame) | 1702 | 45.16 | 0.081 | 0.23 | 0.163 | 0.420 | 0.18 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
