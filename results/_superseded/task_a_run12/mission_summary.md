# Mission summary: task_a_run12

Analysis window: 0.2 s to 201.8 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 201.6 s |
| Ground-truth path length | 35.71 m |
| Closest approach (LiDAR points to footprint) | 0.170 m |
| Near-miss episodes (< 0.10 m) | 0 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.184 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 5 |
| Time waiting for a moving obstacle | 4.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.7 | (2.25, 4.00, 1.57) | 0.144 | 10.3 |
| 2 | B | reached | 44.9 | (6.75, 4.00, 0.00) | 0.094 | 16.5 |
| 3 | D | skipped | 130.4 | (6.75, -1.00, 0.00) | 4.810 | 156.3 |
| 4 | C | reached | 159.5 | (11.25, 4.00, 3.14) | 0.115 | 15.3 |
| 5 | Home | reached | 201.7 | (1.00, 1.00, 0.00) | 0.036 | 13.9 |

Reached waypoints: mean position error 0.097 m, max 0.144 m over 4 waypoints; mean heading error 14.0 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
