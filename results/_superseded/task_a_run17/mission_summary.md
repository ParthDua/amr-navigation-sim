# Mission summary: task_a_run17

Analysis window: 0.2 s to 256.6 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 256.4 s |
| Ground-truth path length | 37.85 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 6 |
| Collision episodes (< 0.02 m) | 4 |
| Min ultrasonic range | 0.020 m |
| Safety stop episodes | 3 |
| Time in safety stop | 7.4 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 12 |
| Time waiting for a moving obstacle | 20.5 s |

Safety stop states entered: STOP_FRONT: 3

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.8 | (2.25, 4.00, 1.57) | 0.086 | 7.5 |
| 2 | B | reached | 44.7 | (6.75, 4.00, 0.00) | 0.072 | 14.7 |
| 3 | D | skipped | 128.0 | (6.75, -1.00, 0.00) | 4.835 | 152.0 |
| 4 | C | reached | 208.4 | (11.25, 4.00, 3.14) | 0.151 | 13.7 |
| 5 | Home | reached | 256.4 | (1.00, 1.00, 0.00) | 0.010 | 12.9 |

Reached waypoints: mean position error 0.080 m, max 0.151 m over 4 waypoints; mean heading error 12.2 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
