# Mission summary: task_a_run14

Analysis window: 0.2 s to 200.4 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 200.2 s |
| Ground-truth path length | 35.72 m |
| Closest approach (LiDAR points to footprint) | 0.118 m |
| Near-miss episodes (< 0.10 m) | 0 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.227 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 0 |
| Time waiting for a moving obstacle | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.9 | (2.25, 4.00, 1.57) | 0.092 | 9.9 |
| 2 | B | reached | 45.5 | (6.75, 4.00, 0.00) | 0.051 | 16.1 |
| 3 | D | skipped | 131.8 | (6.75, -1.00, 0.00) | 4.838 | 158.6 |
| 4 | C | reached | 161.3 | (11.25, 4.00, 3.14) | 0.084 | 13.9 |
| 5 | Home | reached | 200.3 | (1.00, 1.00, 0.00) | 0.045 | 13.6 |

Reached waypoints: mean position error 0.068 m, max 0.092 m over 4 waypoints; mean heading error 13.4 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
