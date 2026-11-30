# Mission summary: task_a_run10

Analysis window: 0.2 s to 200.4 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 200.2 s |
| Ground-truth path length | 35.83 m |
| Closest approach (LiDAR points to footprint) | 0.108 m |
| Near-miss episodes (< 0.10 m) | 0 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.187 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.6 | (2.25, 4.00, 1.57) | 0.129 | 9.3 |
| 2 | B | reached | 49.6 | (6.75, 4.00, 0.00) | 0.065 | 14.5 |
| 3 | D | skipped | 132.5 | (6.75, -1.00, 0.00) | 4.828 | 153.5 |
| 4 | C | reached | 161.1 | (11.25, 4.00, 3.14) | 0.116 | 14.4 |
| 5 | Home | reached | 200.2 | (1.00, 1.00, 0.00) | 0.023 | 13.1 |

Reached waypoints: mean position error 0.083 m, max 0.129 m over 4 waypoints; mean heading error 12.8 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
