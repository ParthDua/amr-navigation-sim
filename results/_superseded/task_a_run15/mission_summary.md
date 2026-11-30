# Mission summary: task_a_run15

Analysis window: 0.2 s to 346.2 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 346.0 s |
| Ground-truth path length | 35.40 m |
| Closest approach (LiDAR points to footprint) | 0.000 m |
| Near-miss episodes (< 0.10 m) | 10 |
| Collision episodes (< 0.02 m) | 11 |
| Min ultrasonic range | 0.020 m |
| Safety stop episodes | 16 |
| Time in safety stop | 16.4 s |
| Waits for a moving obstacle (WAIT_DYNAMIC) | 24 |
| Time waiting for a moving obstacle | 40.7 s |

Safety stop states entered: STOP_FRONT: 14, STOP_REAR: 2

## Waypoints (ground truth at the event time vs goal, map = world frame)

| # | Name | Outcome | t (s) | Goal (x, y, yaw) | Position error (m) | Heading error (deg) |
|---|---|---|---|---|---|---|
| 1 | A | reached | 14.9 | (2.25, 4.00, 1.57) | 0.102 | 9.8 |
| 2 | B | reached | 46.3 | (6.75, 4.00, 0.00) | 0.068 | 16.1 |
| 3 | D | skipped | 127.8 | (6.75, -1.00, 0.00) | 4.829 | 159.2 |
| 4 | C | reached | 161.9 | (11.25, 4.00, 3.14) | 0.111 | 13.0 |
| 5 | Home | skipped | 346.1 | (1.00, 1.00, 0.00) | 10.678 | 23.9 |

Reached waypoints: mean position error 0.094 m, max 0.111 m over 3 waypoints; mean heading error 13.0 deg.
Not reached (excluded from the mean): D (skipped), Home (skipped).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
