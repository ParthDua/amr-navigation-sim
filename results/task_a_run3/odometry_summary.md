# Odometry summary: task_a_run3

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2017 | 35.10 | 1.429 | 16.71 | 0.803 | 1.433 | 4.07 % |
| EKF (wheel + IMU) | 2017 | 35.10 | 0.044 | 0.18 | 0.045 | 0.071 | 0.13 % |
| AMCL (map frame) | 1329 | 35.10 | 0.050 | 5.88 | 0.168 | 0.433 | 0.14 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
