# Odometry summary: task_c_run8

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 1468 | 27.79 | 0.253 | 9.01 | 0.409 | 0.856 | 0.91 % |
| EKF (wheel + IMU) | 1468 | 27.79 | 0.146 | 0.97 | 0.120 | 0.183 | 0.52 % |
| AMCL (map frame) | 1172 | 27.79 | 0.286 | 1.57 | 0.166 | 0.431 | 1.03 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
