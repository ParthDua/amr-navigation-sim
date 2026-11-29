# Mission summary: task_a_run3

Analysis window: 0.2 s to 197.8 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 197.6 s |
| Ground-truth path length | 35.10 m |
| Closest approach (LiDAR points to footprint) | 0.091 m |
| Near-miss episodes (< 0.10 m) | 1 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.238 m |
| Safety stop episodes | 2 |
| Time in safety stop | 0.4 s |

Safety stop states entered: STOP_FRONT: 2

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.5 | (2.25, 4.00, 1.57) | 0.109 | 6.5 |
| 2 | B | reached | 47.4 | (6.75, 4.00, 0.00) | 0.044 | 14.1 |
| 3 | D | skipped | 120.8 | (6.75, -1.00, 0.00) | 4.966 | 43.7 |
| 4 | C | reached | 151.2 | (11.25, 4.00, 3.14) | 0.113 | 11.9 |
| 5 | Home | reached | 197.7 | (1.00, 1.00, 0.00) | 0.041 | 12.4 |

Reached waypoints: mean position error 0.077 m, max 0.113 m over 4 waypoints; mean heading error 11.2 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
