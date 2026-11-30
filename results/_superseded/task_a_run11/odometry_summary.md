# Odometry summary: task_a_run11

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2188 | 35.92 | 4.127 | 50.04 | 1.358 | 4.128 | 11.49 % |
| EKF (wheel + IMU) | 2188 | 35.92 | 0.341 | 1.58 | 0.167 | 0.342 | 0.95 % |
| AMCL (map frame) | 1318 | 35.92 | 0.083 | 1.33 | 0.166 | 0.422 | 0.23 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
