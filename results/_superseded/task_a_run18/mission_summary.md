# Mission summary: task_a_run18

Analysis window: 18.7 s to 264.2 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 245.5 s |
| Ground-truth path length | 39.25 m |
| Closest approach (LiDAR points to footprint) | 0.064 m |
| Near-miss episodes (< 0.10 m) | 1 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.162 m |
| Safety stop episodes | 2 |
| Time in safety stop | 1.5 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 12 |
| Time waiting for a moving obstacle | 29.3 s |

Safety stop states entered: STOP_FRONT: 1, STOP_LIDAR_DROPOUT: 1

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 33.4 | (2.25, 4.00, 1.57) | 0.108 | 9.8 |
| 2 | B | reached | 65.5 | (6.75, 4.00, 0.00) | 0.062 | 12.8 |
| 3 | D | skipped | 148.4 | (6.75, -1.00, 0.00) | 4.850 | 154.1 |
| 4 | C | reached | 182.3 | (11.25, 4.00, 3.14) | 0.144 | 12.3 |
| 5 | Home | reached | 264.1 | (1.00, 1.00, 0.00) | 0.026 | 15.1 |

Reached waypoints: mean position error 0.085 m, max 0.144 m over 4 waypoints; mean heading error 12.5 deg.
Not reached (excluded from the mean): D (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
