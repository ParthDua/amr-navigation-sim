# Odometry summary: task_c_run4

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 1547 | 27.08 | 0.689 | 17.67 | 0.419 | 0.959 | 2.54 % |
| EKF (wheel + IMU) | 1547 | 27.08 | 0.091 | 0.07 | 0.073 | 0.108 | 0.33 % |
| AMCL (map frame) | 1171 | 27.07 | 0.242 | 0.56 | 0.162 | 0.481 | 0.89 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
