# Mission summary: task_c_run7

Analysis window: 4.8 s to 157.6 s

| Metric | Value |
|---|---|
| Mission time (mission_start -> mission_done) | 152.8 s |
| Ground-truth path length | 28.00 m |
| Closest approach (LiDAR points to footprint) | 0.062 m |
| Near-miss episodes (< 0.10 m) | 6 |
| Collision episodes (< 0.02 m) | 0 |
| Min ultrasonic range | 0.233 m |
| Safety stop episodes | 0 |
| Time in safety stop | 0.0 s |

## Waypoints (ground truth at the event time vs goal, map = world frame)

No waypoint events (events with a goal and a reached/outcome field).

Episodes use a hysteresis of 0.02 m: an episode ends only when the clearance is back above threshold + hysteresis. A collision episode is also counted as a near-miss episode.
