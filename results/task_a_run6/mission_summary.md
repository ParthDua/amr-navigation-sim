# Mission summary: task_a_run6

Analysis window: 0.2 s to 440.8 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 440.6 s |
| Ground-truth path length | 28.13 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 17 |
| Collision episodes (< 0.02 m) | 6 |
| Min ultrasonic range | 0.020 m |
| Safety stop episodes | 41 |
| Time in safety stop | 29.6 s |

Safety stop states entered: STOP_FRONT: 40, STOP_REAR: 1

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.9 | (2.25, 4.00, 1.57) | 0.115 | 8.7 |
| 2 | B | reached | 45.9 | (6.75, 4.00, 0.00) | 0.061 | 15.4 |
| 3 | D | skipped | 128.7 | (6.75, -1.00, 0.00) | 4.855 | 150.9 |
| 4 | C | reached | 165.7 | (11.25, 4.00, 3.14) | 0.161 | 12.4 |
| 5 | Home | skipped | 440.6 | (1.00, 1.00, 0.00) | 9.020 | 172.4 |

Reached waypoints: mean position error 0.112 m, max 0.161 m over 3 waypoints; mean heading error 12.1 deg.
Not reached (excluded from the mean): D (skipped), Home (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
