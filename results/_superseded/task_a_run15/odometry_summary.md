# Odometry summary: task_a_run15

| Estimate | Samples | GT path (m) | Final pos err (m) | Final yaw err (deg) | RMS pos err (m) | Max pos err (m) | Final err per m travelled |
|---|---|---|---|---|---|---|---|
| Wheel odometry | 3503 | 35.40 | 3.672 | 98.89 | 2.338 | 3.736 | 10.37 % |
| EKF (wheel + IMU) | 3503 | 35.40 | 3.265 | 0.42 | 1.805 | 3.272 | 9.22 % |
| AMCL (map frame) | 1479 | 34.65 | 5.317 | 140.95 | 1.650 | 5.323 | 15.35 % |

Final error = distance between estimate and ground truth at the last sample. RMS/max over all samples. "Per m travelled" = final error / ground-truth path length.
