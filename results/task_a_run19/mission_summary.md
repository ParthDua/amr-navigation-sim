# Mission summary: task_a_run19

Analysis window: 0.2 s to 255.6 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 255.4 s |
| Ground-truth path length | 39.59 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 4 |
| Collision episodes (< 0.02 m) | 1 |
| Min ultrasonic range | 0.033 m |
| Safety stop episodes | 2 |
| Time in safety stop | 2.2 s |
| Waits for a moving obstacle (WAIT_DYNAMIC or WAIT_BACKOFF) | 12 |
| Time waiting for a moving obstacle | 32.1 s |

Safety stop states entered: STOP_FRONT: 2

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.6 | (2.25, 4.00, 1.57) | 0.116 | 6.2 |
| 2 | B | reached | 45.3 | (6.75, 4.00, 0.00) | 0.032 | 15.1 |
| 3 | D | skipped | 128.0 | (6.75, -1.00, 0.00) | 4.869 | 155.0 |
| 4 | C | reached | 172.9 | (11.25, 4.00, 3.14) | 0.031 | 14.7 |
| 5 | Home | reached | 255.6 | (1.00, 1.00, 0.00) | 0.047 | 12.4 |

Reached waypoints: mean position error 0.057 m, max 0.116 m over 4 waypoints; mean heading error 12.1 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
