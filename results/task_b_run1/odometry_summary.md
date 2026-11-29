# Odometry summary: task_b_run1

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2188 | 44.64 | 5.257 | 50.44 | 1.765 | 5.258 | 11.78 % |
| EKF (wheel + IMU) | 2188 | 44.64 | 0.069 | 0.10 | 0.044 | 0.074 | 0.15 % |
| AMCL (map frame) | 1787 | 44.63 | 0.089 | 10.62 | 0.153 | 0.361 | 0.20 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
