# Odometry summary: task_a_run19

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2595 | 39.59 | 4.981 | 49.85 | 1.616 | 4.983 | 12.58 % |
| EKF (wheel + IMU) | 2595 | 39.59 | 0.220 | 1.59 | 0.073 | 0.247 | 0.55 % |
| AMCL (map frame) | 1529 | 39.38 | 0.072 | 1.62 | 0.151 | 0.413 | 0.18 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
