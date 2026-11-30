# Odometry summary: task_a_run12

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2066 | 35.71 | 1.176 | 28.90 | 1.018 | 1.745 | 3.29 % |
| EKF (wheel + IMU) | 2066 | 35.71 | 0.065 | 0.59 | 0.070 | 0.130 | 0.18 % |
| AMCL (map frame) | 1230 | 35.71 | 0.062 | 10.97 | 0.172 | 0.491 | 0.17 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
