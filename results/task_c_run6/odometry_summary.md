# Odometry summary: task_c_run6

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 1727 | 27.83 | 1.742 | 24.05 | 0.529 | 1.742 | 6.26 % |
| EKF (wheel + IMU) | 1727 | 27.83 | 0.094 | 0.68 | 0.144 | 0.205 | 0.34 % |
| AMCL (map frame) | 1192 | 27.82 | 0.178 | 4.12 | 0.163 | 0.484 | 0.64 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
