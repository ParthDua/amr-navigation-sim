# Mission summary: task_b_run1

Analysis window: 2.8 s to 214.8 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 212.0 s |
| Ground-truth path length | 44.64 m |
| Closest approach (LiDAR points to footprint) | 0.136 m |
| Near-miss episodes (< 0.10 m) | 0 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.269 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

No waypoint events (events with a goal and a reached/outcome field).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
