# Mission summary: task_b_run3

Analysis window: 3.2 s to 200.8 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 197.6 s |
| Ground-truth path length | 45.16 m |
| Closest approach (LiDAR points to footprint) | 0.084 m |
| Near-miss episodes (< 0.10 m) | 1 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.244 m |
| Safety stop episodes | 1 |
| Time in safety stop | 1.0 s |

Safety stop states entered: STOP_FRONT: 1

## Waypoints (ground truth at the event time vs goal, map = world frame)

No waypoint events (events with a goal and a reached/outcome field).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
