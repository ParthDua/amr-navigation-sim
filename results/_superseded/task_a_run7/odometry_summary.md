# Odometry summary: task_a_run7

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 2451 | 38.46 | 15.005 | 73.38 | 4.395 | 15.024 | 39.01 % |
| EKF (wheel + IMU) | 2451 | 38.46 | 3.226 | 2.58 | 1.565 | 3.227 | 8.39 % |
| AMCL (map frame) | 1460 | 38.44 | 0.098 | 2.96 | 1.002 | 2.643 | 0.25 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
