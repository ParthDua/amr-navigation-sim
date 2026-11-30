# Mission summary: task_a_run13

Analysis window: 0.2 s to 202.6 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 202.4 s |
| Ground-truth path length | 35.88 m |
| Closest approach (LiDAR points to footprint) | 0.103 m |
| Near-miss episodes (< 0.10 m) | 0 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.201 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 2 |
| Time waiting for a moving obstacle | 4.5 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.9 | (2.25, 4.00, 1.57) | 0.134 | 13.9 |
| 2 | B | reached | 45.6 | (6.75, 4.00, 0.00) | 0.050 | 13.5 |
| 3 | D | skipped | 128.2 | (6.75, -1.00, 0.00) | 4.852 | 151.9 |
| 4 | C | reached | 161.5 | (11.25, 4.00, 3.14) | 0.074 | 13.7 |
| 5 | Home | reached | 202.5 | (1.00, 1.00, 0.00) | 0.038 | 13.0 |

Reached waypoints: mean position error 0.074 m, max 0.134 m over 4 waypoints; mean heading error 13.5 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
