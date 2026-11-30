# Mission summary: task_a_run9

Analysis window: 0.2 s to 241.2 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 241.0 s |
| Ground-truth path length | 37.75 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 3 |
| Collision episodes (< 0.02 m) | 2 |
| Min ultrasonic range | 0.020 m |
| Safety stop episodes | 3 |
| Time in safety stop | 4.0 s |

Safety stop states entered: STOP_FRONT: 3

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 15.8 | (2.25, 4.00, 1.57) | 0.142 | 9.2 |
| 2 | B | reached | 52.7 | (6.75, 4.00, 0.00) | 0.068 | 14.3 |
| 3 | D | skipped | 135.5 | (6.75, -1.00, 0.00) | 4.856 | 152.1 |
| 4 | C | reached | 182.8 | (11.25, 4.00, 3.14) | 0.153 | 13.4 |
| 5 | Home | reached | 241.0 | (1.00, 1.00, 0.00) | 0.050 | 11.9 |

Reached waypoints: mean position error 0.103 m, max 0.153 m over 4 waypoints; mean heading error 12.2 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
