# Odometry summary: task_b_run4

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2084 | 45.11 | 5.278 | 50.86 | 2.402 | 5.296 | 11.70 % |
| EKF (wheel + IMU) | 2084 | 45.11 | 0.387 | 3.94 | 0.189 | 0.411 | 0.86 % |
| AMCL (map frame) | 1746 | 45.11 | 0.098 | 10.56 | 0.166 | 0.455 | 0.22 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
