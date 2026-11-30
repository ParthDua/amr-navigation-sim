# Mission summary: task_a_run20

Analysis window: 0.2 s to 203.0 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 202.8 s |
| Ground-truth path length | 36.21 m |
| Closest approach (LiDAR points to footprint) | 0.078 m |
| Near-miss episodes (< 0.10 m) | 1 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.204 m |
| Safety stop episodes | 1 |
| Time in safety stop | 0.4 s |
| Waits for a moving obstacle (WAIT_DYNAMIC or WAIT_BACKOFF) | 2 |
| Time waiting for a moving obstacle | 1.5 s |

Safety stop states entered: STOP_FRONT: 1

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.9 | (2.25, 4.00, 1.57) | 0.116 | 12.8 |
| 2 | B | reached | 47.5 | (6.75, 4.00, 0.00) | 0.058 | 14.2 |
| 3 | D | skipped | 130.5 | (6.75, -1.00, 0.00) | 4.848 | 153.2 |
| 4 | C | reached | 160.0 | (11.25, 4.00, 3.14) | 0.136 | 14.4 |
| 5 | Home | reached | 202.8 | (1.00, 1.00, 0.00) | 0.006 | 13.0 |

Reached waypoints: mean position error 0.079 m, max 0.136 m over 4 waypoints; mean heading error 13.6 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
