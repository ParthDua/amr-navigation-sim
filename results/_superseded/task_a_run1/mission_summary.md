# Mission summary: task_a_run1

Analysis window: 0.9 s to 210.0 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 209.2 s |
| Ground-truth path length | 35.19 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 1 |
| Collision episodes (< 0.02 m) | 1 |
| Min ultrasonic range | 0.263 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 13.5 | (2.25, 4.00, 1.57) | 0.100 | 6.2 |
| 2 | B | reached | 46.2 | (6.75, 4.00, 0.00) | 0.061 | 16.4 |
| 3 | C | reached | 82.6 | (11.25, 4.00, 3.14) | 0.092 | 13.8 |
| 4 | D | skipped | 170.9 | (6.75, -1.00, 0.00) | 6.856 | 88.9 |
| 5 | Home | reached | 209.8 | (1.00, 1.00, 0.00) | 0.021 | 14.1 |

Mean position error 1.426 m, max 6.856 m over 5 waypoints.

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
