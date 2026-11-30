# Mission summary: task_a_run8

Analysis window: 1.2 s to 201.4 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 200.2 s |
| Ground-truth path length | 35.74 m |
| Closest approach (LiDAR points to footprint) | 0.064 m |
| Near-miss episodes (< 0.10 m) | 1 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.194 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 13.7 | (2.25, 4.00, 1.57) | 0.132 | 10.1 |
| 2 | B | reached | 44.7 | (6.75, 4.00, 0.00) | 0.052 | 12.8 |
| 3 | D | skipped | 128.1 | (6.75, -1.00, 0.00) | 4.853 | 152.5 |
| 4 | C | reached | 160.4 | (11.25, 4.00, 3.14) | 0.099 | 15.3 |
| 5 | Home | reached | 201.2 | (1.00, 1.00, 0.00) | 0.021 | 13.4 |

Reached waypoints: mean position error 0.076 m, max 0.132 m over 4 waypoints; mean heading error 12.9 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
