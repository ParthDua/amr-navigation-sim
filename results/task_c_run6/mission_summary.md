# Mission summary: task_c_run6

Analysis window: 5.0 s to 169.3 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 164.2 s |
| Ground-truth path length | 27.81 m |
| Closest approach (LiDAR points to footprint) | 0.046 m |
| Near-miss episodes (< 0.10 m) | 4 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.224 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

No waypoint events (events with a goal and a reached/outcome field).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
