# Mission summary: task_a_run2

Analysis window: 1.0 s to 204.0 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 203.0 s |
| Ground-truth path length | 35.12 m |
| Closest approach (LiDAR points to footprint) | 0.001 m |
| Near-miss episodes (< 0.10 m) | 2 |
| Collision episodes (< 0.02 m) | 1 |
| Min ultrasonic range | 0.094 m |
| Safety stop episodes | 2 |
| Time in safety stop | 1.1 s |

Safety stop states entered: STOP_FRONT: 2

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 13.4 | (2.25, 4.00, 1.57) | 0.082 | 3.4 |
| 2 | B | reached | 46.4 | (6.75, 4.00, 0.00) | 0.064 | 15.5 |
| 3 | D | skipped | 121.3 | (6.75, -1.00, 0.00) | 4.648 | 91.0 |
| 4 | C | reached | 155.2 | (11.25, 4.00, 3.14) | 0.083 | 15.3 |
| 5 | Home | reached | 203.9 | (1.00, 1.00, 0.00) | 0.060 | 12.2 |

Reached waypoints: mean position error 0.072 m, max 0.083 m over 4 waypoints; mean heading error 11.6 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
