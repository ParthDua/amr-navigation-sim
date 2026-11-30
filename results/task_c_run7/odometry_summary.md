# Odometry summary: task_c_run7

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 1609 | 28.01 | 0.308 | 11.60 | 0.312 | 0.726 | 1.10 % |
| EKF (wheel + IMU) | 1609 | 28.01 | 0.193 | 3.02 | 0.133 | 0.258 | 0.69 % |
| AMCL (map frame) | 1241 | 27.98 | 0.173 | 7.68 | 0.174 | 0.481 | 0.62 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
