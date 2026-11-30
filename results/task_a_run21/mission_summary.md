# Mission summary: task_a_run21

Analysis window: 0.2 s to 222.4 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 222.2 s |
| Ground-truth path length | 38.33 m |
| Closest approach (LiDAR points to footprint) | 0.005 m |
| Near-miss episodes (< 0.10 m) | 2 |
| Collision episodes (< 0.02 m) | 1 |
| Min ultrasonic range | 0.063 m |
| Safety stop episodes | 1 |
| Time in safety stop | 0.2 s |
| Waits for a moving obstacle (WAIT_DYNAMIC or WAIT_BACKOFF) | 11 |
| Time waiting for a moving obstacle | 18.7 s |

Safety stop states entered: STOP_FRONT: 1

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 15.0 | (2.25, 4.00, 1.57) | 0.091 | 9.0 |
| 2 | B | reached | 46.6 | (6.75, 4.00, 0.00) | 0.059 | 16.1 |
| 3 | D | skipped | 129.9 | (6.75, -1.00, 0.00) | 4.863 | 156.1 |
| 4 | C | reached | 173.4 | (11.25, 4.00, 3.14) | 0.066 | 14.1 |
| 5 | Home | reached | 222.2 | (1.00, 1.00, 0.00) | 0.035 | 12.8 |

Reached waypoints: mean position error 0.063 m, max 0.091 m over 4 waypoints; mean heading error 13.0 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
