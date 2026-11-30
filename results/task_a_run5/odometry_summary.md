# Odometry summary: task_a_run5

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2065 | 36.17 | 4.647 | 46.40 | 1.544 | 4.650 | 12.85 % |
| EKF (wheel + IMU) | 2065 | 36.17 | 0.672 | 1.47 | 0.295 | 0.675 | 1.86 % |
| AMCL (map frame) | 1261 | 36.17 | 0.072 | 1.96 | 0.165 | 0.484 | 0.20 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
