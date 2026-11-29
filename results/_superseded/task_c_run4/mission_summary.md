# Mission summary: task_c_run4

Analysis window: 4.8 s to 150.6 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 145.7 s |
| Ground-truth path length | 27.06 m |
| Closest approach (LiDAR points to footprint) | 0.046 m |
| Near-miss episodes (< 0.10 m) | 3 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.223 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

No waypoint events (events with a goal and a reached/outcome field).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
