# Odometry summary: task_a_run4

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2067 | 36.21 | 2.028 | 31.51 | 0.908 | 2.030 | 5.60 % |
| EKF (wheel + IMU) | 2067 | 36.21 | 0.244 | 2.26 | 0.090 | 0.271 | 0.68 % |
| AMCL (map frame) | 1225 | 36.21 | 0.061 | 9.65 | 0.172 | 0.424 | 0.17 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
