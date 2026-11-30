# Mission summary: task_a_run5

Analysis window: 0.2 s to 202.2 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 202.0 s |
| Ground-truth path length | 36.17 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 2 |
| Collision episodes (< 0.02 m) | 1 |
| Min ultrasonic range | 0.221 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.8 | (2.25, 4.00, 1.57) | 0.095 | 9.0 |
| 2 | B | reached | 45.5 | (6.75, 4.00, 0.00) | 0.064 | 15.7 |
| 3 | D | skipped | 128.3 | (6.75, -1.00, 0.00) | 4.838 | 158.2 |
| 4 | C | reached | 161.4 | (11.25, 4.00, 3.14) | 0.141 | 13.1 |
| 5 | Home | reached | 202.2 | (1.00, 1.00, 0.00) | 0.031 | 14.0 |

Reached waypoints: mean position error 0.083 m, max 0.141 m over 4 waypoints; mean heading error 12.9 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
