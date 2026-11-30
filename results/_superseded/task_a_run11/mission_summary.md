# Mission summary: task_a_run11

Analysis window: 0.2 s to 214.6 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 214.4 s |
| Ground-truth path length | 35.92 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 2 |
| Collision episodes (< 0.02 m) | 1 |
| Min ultrasonic range | 0.096 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 4 |
| Time waiting for a moving obstacle | 0.8 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.5 | (2.25, 4.00, 1.57) | 0.079 | 1.4 |
| 2 | B | reached | 44.9 | (6.75, 4.00, 0.00) | 0.037 | 15.9 |
| 3 | D | skipped | 127.4 | (6.75, -1.00, 0.00) | 4.869 | 155.6 |
| 4 | C | reached | 163.5 | (11.25, 4.00, 3.14) | 0.043 | 14.2 |
| 5 | Home | reached | 214.6 | (1.00, 1.00, 0.00) | 0.023 | 13.0 |

Reached waypoints: mean position error 0.046 m, max 0.079 m over 4 waypoints; mean heading error 11.1 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
