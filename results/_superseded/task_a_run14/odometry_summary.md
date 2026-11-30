# Odometry summary: task_a_run14

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2038 | 35.72 | 1.099 | 24.78 | 0.918 | 1.586 | 3.08 % |
| EKF (wheel + IMU) | 2038 | 35.72 | 0.138 | 0.83 | 0.064 | 0.168 | 0.39 % |
| AMCL (map frame) | 1221 | 35.72 | 0.066 | 11.38 | 0.167 | 0.533 | 0.18 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
