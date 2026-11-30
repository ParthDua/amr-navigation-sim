# Mission summary: task_a_run4

Analysis window: 0.2 s to 203.2 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 203.0 s |
| Ground-truth path length | 36.21 m |
| Closest approach (LiDAR points to footprint) | 0.045 m |
| Near-miss episodes (< 0.10 m) | 1 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.134 m |
| Safety stop episodes | 3 |
| Time in safety stop | 2.9 s |

Safety stop states entered: STOP_FRONT: 3

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.6 | (2.25, 4.00, 1.57) | 0.114 | 8.1 |
| 2 | B | reached | 47.3 | (6.75, 4.00, 0.00) | 0.052 | 14.8 |
| 3 | D | skipped | 130.5 | (6.75, -1.00, 0.00) | 4.848 | 157.1 |
| 4 | C | reached | 158.7 | (11.25, 4.00, 3.14) | 0.154 | 12.9 |
| 5 | Home | reached | 203.1 | (1.00, 1.00, 0.00) | 0.028 | 12.1 |

Reached waypoints: mean position error 0.087 m, max 0.154 m over 4 waypoints; mean heading error 12.0 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
