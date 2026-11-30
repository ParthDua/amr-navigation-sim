# Odometry summary: task_a_run13

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2063 | 35.88 | 2.429 | 34.89 | 1.079 | 2.431 | 6.77 % |
| EKF (wheel + IMU) | 2063 | 35.88 | 0.132 | 1.83 | 0.127 | 0.244 | 0.37 % |
| AMCL (map frame) | 1257 | 35.88 | 0.053 | 3.43 | 0.177 | 0.426 | 0.15 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
