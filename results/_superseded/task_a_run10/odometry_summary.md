# Odometry summary: task_a_run10

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2046 | 35.83 | 0.936 | 24.24 | 0.706 | 1.086 | 2.61 % |
| EKF (wheel + IMU) | 2046 | 35.83 | 0.156 | 1.38 | 0.067 | 0.176 | 0.44 % |
| AMCL (map frame) | 1246 | 35.83 | 0.071 | 1.75 | 0.168 | 0.402 | 0.20 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
