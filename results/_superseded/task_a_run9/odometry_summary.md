# Odometry summary: task_a_run9

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2454 | 37.75 | 14.969 | 77.58 | 4.670 | 14.976 | 39.65 % |
| EKF (wheel + IMU) | 2454 | 37.75 | 0.797 | 1.89 | 0.334 | 0.811 | 2.11 % |
| AMCL (map frame) | 1503 | 37.75 | 0.055 | 1.55 | 0.204 | 0.754 | 0.15 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
