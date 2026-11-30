# Mission summary: task_a_run16

Analysis window: 0.2 s to 211.8 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 211.6 s |
| Ground-truth path length | 36.06 m |
| Closest approach (LiDAR points to footprint) | 0.171 m |
| Near-miss episodes (< 0.10 m) | 0 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.215 m |
| Safety stop episodes | 1 |
| Time in safety stop | 2.3 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 4 |
| Time waiting for a moving obstacle | 8.2 s |

Safety stop states entered: STOP_FRONT: 1

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.7 | (2.25, 4.00, 1.57) | 0.134 | 8.9 |
| 2 | B | reached | 44.9 | (6.75, 4.00, 0.00) | 0.062 | 13.5 |
| 3 | D | skipped | 127.9 | (6.75, -1.00, 0.00) | 4.854 | 152.5 |
| 4 | C | reached | 167.4 | (11.25, 4.00, 3.14) | 0.058 | 13.8 |
| 5 | Home | reached | 211.6 | (1.00, 1.00, 0.00) | 0.041 | 13.1 |

Reached waypoints: mean position error 0.074 m, max 0.134 m over 4 waypoints; mean heading error 12.3 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
