# Mission summary: task_a_run7

Analysis window: 0.2 s to 240.6 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 240.4 s |
| Ground-truth path length | 38.46 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 3 |
| Collision episodes (< 0.02 m) | 3 |
| Min ultrasonic range | 0.020 m |
| Safety stop episodes | 9 |
| Time in safety stop | 5.7 s |

Safety stop states entered: STOP_FRONT: 9

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.6 | (2.25, 4.00, 1.57) | 0.130 | 5.8 |
| 2 | B | reached | 45.0 | (6.75, 4.00, 0.00) | 0.061 | 14.5 |
| 3 | D | skipped | 127.9 | (6.75, -1.00, 0.00) | 4.833 | 155.0 |
| 4 | C | reached | 169.3 | (11.25, 4.00, 3.14) | 1.692 | 12.7 |
| 5 | Home | reached | 240.5 | (1.00, 1.00, 0.00) | 0.005 | 12.9 |

Reached waypoints: mean position error 0.472 m, max 1.692 m over 4 waypoints; mean heading error 11.5 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
