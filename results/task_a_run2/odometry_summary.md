# Odometry summary: task_a_run2

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2085 | 35.12 | 2.055 | 24.08 | 0.867 | 2.056 | 5.85 % |
| EKF (wheel + IMU) | 2085 | 35.12 | 0.172 | 1.79 | 0.095 | 0.180 | 0.49 % |
| AMCL (map frame) | 1306 | 35.12 | 0.064 | 6.58 | 0.157 | 0.386 | 0.18 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
