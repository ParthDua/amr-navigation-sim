# Odometry summary: task_a_run6

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 4453 | 28.13 | 2.406 | 20.89 | 1.894 | 2.406 | 8.55 % |
| EKF (wheel + IMU) | 4453 | 28.13 | 1.534 | 0.59 | 1.041 | 1.534 | 5.45 % |
| AMCL (map frame) | 2090 | 27.98 | 0.100 | 3.49 | 0.174 | 0.897 | 0.36 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
