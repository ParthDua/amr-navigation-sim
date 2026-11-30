# 06 Safety layer: safety_gate and scan_relay

Package: `src/amr_safety`. Files:

| File | What it is |
|---|---|
| `amr_safety/safety_logic.py` | The rules as pure Python functions (no ROS). This is the bit to understand. |
| `amr_safety/safety_gate.py` | ROS node: collects inputs, calls `decide()` at 20 Hz, publishes the safe command. |
| `amr_safety/scan_relay.py` | ROS node: copies `/scan_raw` to `/scan`; the LiDAR-dropout fault switch. |
| `config/safety.yaml` | Every threshold. Nothing numeric is hard-coded in the nodes. |
| `launch/safety.launch.py` | Starts both nodes. Args: `use_sim_time` (default true), `safety_params`. |
| `test/test_safety_logic.py` | 55 pytest cases for the rules. |

## 1. Concept: why a separate gate?

Nav2 already avoids obstacles, so why add another layer? **Defence in depth**: don't rely on
one thing being right.

- The planner can be **wrong**: the map is out of date, the costmap misses a low box the
  LiDAR plane goes over, localisation drifts and the robot thinks it's 30 cm from where it is.
- The planner can be **dead or stuck**: Nav2 crashes or freezes while its last
  `/cmd_vel` is still running. Gazebo's diff drive (like many real motor drivers) keeps
  running the last command it got. Nothing stops the robot.
- A **sensor can fail**: if the LiDAR goes quiet, Nav2 keeps planning on an old picture
  of the world.

The gate is small, simple and independent. It doesn't plan anything. It only looks at
the raw ultrasonic ranges and checks that the sensors are alive, and it can only ever
**reduce** the commanded speed, never increase it. Small and simple means we can test
every rule (that's what the 55 unit tests do). On a real robot this job would run on a
separate microcontroller or a safety PLC. Here it's a separate ROS node, which is the
simplest honest version.

### Topic diagram

```
LiDAR path:
  Gazebo LiDAR -> bridge -> /scan_raw -> [scan_relay] -> /scan -> Nav2, SLAM/AMCL, safety_gate
                                              ^
                    /fault/lidar_dropout -----+   (std_srvs/SetBool: true = drop scans)

Command path:
  Nav2 / teleop -> /cmd_vel -> [safety_gate] -> /cmd_vel_safe -> bridge -> Gazebo diff drive
                                 ^    ^   |
     /ultrasonic/us_*/range (x4) +    |   +-> /safety/status  (std_msgs/String, JSON)
                           /scan -----+   +-> /safety/stopped (std_msgs/Bool)
```

## 2. The rules (state table)

`decide()` checks the rules **in this order**, and the first one that matches wins:

| # | Condition | State | Output vx | Output wz | `/safety/stopped` |
|---|---|---|---|---|---|
| 1 | `/scan` never received, or older than `scan_timeout` | `STOP_LIDAR_DROPOUT` | 0 | 0 | true |
| 2 | `/cmd_vel` never received, or older than `cmd_timeout` (or NaN) | `IDLE` | 0 | 0 | false |
| 2b | vx >= 0 and a fresh `/safety/dynamic_backoff` = true: the command is replaced by vx = -`backoff_speed`, wz = 0, then the rear checks 4a-c apply | `WAIT_BACKOFF` (or a rear STOP/SLOW) | -0.15 (scaled near a rear obstacle) | 0 | false |
| 3a | vx > 0 and a front ultrasonic is missing/older than `range_timeout` | `STOP_NO_SENSOR_DATA` | 0 | kept | true |
| 3b | vx > 0 and front gap < `stop_distance` | `STOP_FRONT` | 0 | kept | true |
| 3c | vx > 0 and front gap < `slow_distance` | `SLOW` | vx x scale | kept | false |
| 3d | vx > 0, the front checks allow motion, and a fresh `/safety/dynamic_hold` = true (younger than `dynamic_hold_timeout`) | `WAIT_DYNAMIC` | 0 | kept | false |
| 4a-c | vx < 0: same three checks with the **rear** sensors | `STOP_NO_SENSOR_DATA` / `STOP_REAR` / `SLOW` | | | |
| 5 | anything else (clear path, or pure rotation vx = 0) | `OK` | vx | wz | false |

Key ideas:

- **Directional blocking.** A wall in front blocks only *forward* motion. The robot can
  still rotate and reverse, so it (or Nav2's "back up" recovery) can get itself out.
  A rear obstacle blocks only *backward* motion.
- **Slow zone.** `scale = (gap - stop) / (slow - stop)`, clamped to 0..1. With 0.25/0.50:
  gap 0.50 -> x1.0, 0.375 -> x0.5, 0.30 -> x0.2, 0.25 -> x0. Only the speed *towards*
  the obstacle is scaled. Turning is left alone. The brief only asks for forward
  slowing; I mirrored it for reversing because it's the same rule and just as useful.
- **Fail-safe.** If we don't know, we stop. A missing or stale reading counts as
  "blocked", never as "clear". A stale "4.0 m, all clear" must not be trusted.
- **LiDAR dropout is a full stop** (even rotation), because Nav2, SLAM and AMCL all depend
  on it. Without it the robot doesn't know where it is.
- **Front/rear combine:** `front_min = min(front_left, front_right)` and
  `front_age = age of the OLDEST of the two`. If one sensor is dead, that side is blocked.
- **WAIT_DYNAMIC** (Task A only): `dynamic_obstacle_monitor` predicts that driving on would
  meet the moving box (design doc 08). Forward motion waits and turning is allowed. The metrics
  count it separately from the STOP states: it is a planned wait, not an emergency stop.
- **WAIT_BACKOFF** (Task A only): the monitor predicts the box would reach the robot even if it
  stood still (for example, Nav2 stopped it with the nose at the edge of the box's path). The
  gate then reverses slowly with no turning, and the rear ultrasonics guard the reverse. This is
  the only state in which the gate commands motion that Nav2 did not ask for. It is counted with
  the waits.
- **IDLE is not a fault.** Nav2 stops publishing when a goal finishes. The gate then
  sends zeros so Gazebo doesn't keep running the last command.

Readings follow REP 117 (`range_reading_to_gap`): `+inf` = nothing seen, `-inf` =
closer than min_range (treated as 0 m), `NaN` = invalid (ignored, so a sensor that only
sends NaN goes stale and blocks its direction).

## 3. Parameters and why these values

Robot limits (from `amr_description/config/robot.yaml`): max speed **v = 0.5 m/s**, max
deceleration **a = 1.0 m/s²** (the Gazebo DiffDrive acceleration limit).

**Braking distance** from full speed: `d = v² / (2a) = 0.5² / (2 x 1.0) = 0.25 / 2 = 0.125 m`
(taking `t = v/a = 0.5 s`).

**Latency** (how far we travel before braking even starts), worst case:

| Delay | Worst case |
|---|---|
| Ultrasonic reading is up to one period old (10 Hz) | 0.10 s |
| Gate timer waits up to one period (20 Hz) | 0.05 s |
| Bridge + Gazebo physics step | ~0.02 s |
| **Total** | **~0.17 s -> 0.5 x 0.17 = 0.085 m (call it 0.1 m)** |

So stopping from full speed needs about **0.125 + 0.1 = 0.225 m**, plus ~0.01 m sensor noise.
`stop_distance = 0.25 m` covers that, **but the margin is small (~2-3 cm)** if an
obstacle suddenly appears right at 0.25 m while we're at full speed (for example
someone steps in front). The front sensors sit on the chassis face (0.48 m ahead of the
axle), so the range they report is the real bumper-to-obstacle gap. Nothing needs adding.

In normal driving the **slow zone does most of the work**. Between 0.50 and 0.25 m the
command is `v = 0.5 x (gap - 0.25) / 0.25 = 2 x (gap - 0.25)`. Following this needs a
deceleration of `dv/dt = 2 x d(gap)/dt = -2v`, which is at most 2 x 0.5 = **1.0 m/s²**
(right at the robot's limit when entering the zone at full speed, and less after that).
So the robot can actually follow the slow-down curve and arrives at 0.25 m already
almost stopped.

| Parameter | Value | Why |
|---|---|---|
| `rate` | 20.0 Hz | Twice the 10 Hz sensor rate, so the gate never adds more than 50 ms. Same rate as Nav2's controller. |
| `stop_distance` | 0.25 m | 0.125 m braking + ~0.1 m latency travel + noise (see above). |
| `slow_distance` | 0.50 m | Gives a 0.25 m ramp that needs at most 1.0 m/s² to follow (see above). |
| `scan_timeout` | 0.5 s | 5 missed LiDAR scans at 10 Hz. One or two late scans are normal jitter, 5 is a dropout. |
| `range_timeout` | 0.5 s | 5 missed ultrasonic readings at 10 Hz. Same reasoning. |
| `cmd_timeout` | 0.5 s | Nav2 publishes at 20 Hz, so 10 missed messages means the planner is gone. |
| `dropout_start_sec` / `dropout_duration_sec` | -1 (off) | Set them (e.g. 20.0 / 5.0) for a reproducible demo. |

Cost of the LiDAR timeout: at 0.5 m/s the robot drives 0.25 m "LiDAR-blind" before the
gate notices, then 0.125 m braking. The ultrasonics are still active during that time,
so front/rear protection keeps working.

YAML gotcha: the nodes declare these parameters as doubles **with no default in code**,
so write `20.0`, not `20`. If a value is missing, the node refuses to start
(`ParameterUninitializedException`). `SafetyParams.validate()` also refuses nonsense such
as `slow_distance <= stop_distance`.

## 4. Implementation notes (things an interviewer may poke at)

- **Timer, not callback-driven.** The gate publishes from a 20 Hz timer, not from the
  `/cmd_vel` callback. Otherwise, when `/cmd_vel` stops (Nav2 crashed), the gate would
  stop too, and Gazebo would keep the last command forever.
- **Ages use receive time on the node clock.** Each callback stores
  `self.get_clock().now()` and the timer computes `now - received`. With
  `use_sim_time: true` this is sim time, so it still works if Gazebo runs slower than real
  time. Header stamps are not used: they can be zero, come from another clock, or be
  set by a buggy driver.
- **Clock jumps.** If sim time goes backwards (world reset), ages become negative.
  `is_stale()` treats a negative age as stale (fail-safe). The next message gets a fresh
  stamp and everything recovers.
- **QoS.** Sensor subscriptions use `qos_profile_sensor_data` (best effort, small queue).
  A best-effort subscriber can receive from both best-effort and reliable publishers, so
  it always connects. The relay republishes `/scan` as reliable (depth 10) because some
  consumers (e.g. slam_toolbox) subscribe reliably, and a reliable subscriber can't
  receive from a best-effort publisher.
- **Logging only on transitions.** `WARN` when entering SLOW or any STOP_ state, `INFO`
  when entering OK or IDLE, each with the time in seconds (sim time in the real
  system). The brief asked for WARN on transitions and INFO on OK. I made IDLE an INFO
  too, because it's normal at every goal end.
- **Shutdown.** On Ctrl-C the gate publishes one zero Twist before exiting.
- **Status JSON.** `{"state","reason","front_min","rear_min","scan_age"}`. JSON has no
  infinity, so "nothing seen / never received" is `null`.

## 5. The LiDAR-dropout fault

`scan_relay` sits between the bridge (`/scan_raw`) and everyone else (`/scan`). During a
dropout it simply **stops publishing**, which is exactly what a real unplugged or crashed
LiDAR driver looks like to the rest of the system.

```bash
# start / end by hand
ros2 service call /fault/lidar_dropout std_srvs/srv/SetBool "{data: true}"
ros2 service call /fault/lidar_dropout std_srvs/srv/SetBool "{data: false}"

# scheduled (reproducible demo): 20 s after the first scan, for 5 s
ros2 launch amr_safety safety.launch.py safety_params:=/path/with/dropout_start_sec_20.yaml
#   or edit config/safety.yaml: dropout_start_sec: 20.0, dropout_duration_sec: 5.0
```

- The schedule is counted from the **first `/scan_raw` message**, not from node start,
  so sim time is definitely running and the delay doesn't depend on how long Gazebo took
  to load.
- `data: false` ends **any** dropout, including a scheduled one (it cancels the schedule).
- The relay logs `FAULT START` (WARN) and `FAULT END` (INFO, with the number of scans
  dropped) with timestamps, for the report.

What happens downstream: after 0.5 s the gate goes to `STOP_LIDAR_DROPOUT` and publishes
zeros. When scans come back, it returns to OK on the next timer tick. Nav2 also notices
(costmap "sensor data out of date"), and its progress checker may abort the goal if the
dropout lasts too long. That's expected and worth showing in the video.

Measured in the smoke test (wall time, fake 10 Hz scans): scheduled fault start at
t = 425.10 s, gate stop at 425.50 s (0.40 s later, since the last scan was already
~0.1 s old). Fault end at 429.10 s, gate back to OK at 429.10 s. 40 scans dropped in
4 s, which matches 10 Hz.

## 5b. Fault demos (measured, 30 Nov)
`ros2 launch amr_bringup fault_demo.launch.py fault:=ultrasonic|lidar` (scenario numbers in
`amr_bringup/config/faults.yaml`). No Nav2: `fault_driver` sends a constant forward command and
ignores every sensor, so the gate is the only thing that can stop the robot.

| Fault | Logged sequence (sim time, `results/fault_*/launch.log`) | Result |
|---|---|---|
| Ultrasonic e-stop: 0.12 m high box below the LiDAR plane, robot at 0.3 m/s | 9.25 s OK -> SLOW (0.47 m), 11.95 s SLOW -> STOP_FRONT (0.24 m), held until the command ended at 33.1 s | Stopped with the front 0.264 m from the box (ground truth, `trajectory.csv`); min ultrasonic 0.228 m. The LiDAR never saw the box. |
| LiDAR dropout: scan_relay drops /scan for 5 s while driving at 0.2 m/s | 12.00 s FAULT START, 12.45 s OK -> STOP_LIDAR_DROPOUT (/scan 0.55 s old), 17.00 s FAULT END (50 scans dropped), 17.05 s -> OK | Detected 0.45 s after the fault (scan_timeout 0.5 s at 10 Hz); recovered 0.05 s after scans returned, automatically. |

Both runs: no collision, no node crash. The first ultrasonic run (before the release margin)
reached the same stop point but with STOP/SLOW flicker; it was overwritten by the re-run.

## 6. How to test

Unit tests (no ROS needed, any Python with pytest):

```bash
python3 -m pytest src/amr_safety/test -q        # 55 passed
```

They cover every state, directional blocking (forward blocked but rotate/reverse
allowed, and the reverse), slow-zone scaling (parametrised points), exact boundaries
(0.25, 0.50, timeout = 0.5), stale/missing sensors, NaN commands, clock jumps, REP 117
values and parameter validation.

ROS smoke test without a simulator:

```bash
export ROS_DOMAIN_ID=77
ros2 launch amr_safety safety.launch.py use_sim_time:=false
# other terminals:
ros2 topic pub -r 10 /scan_raw sensor_msgs/msg/LaserScan "{header: {frame_id: lidar_link}}"
for s in us_front_left us_front_right us_rear_left us_rear_right; do
  ros2 topic pub -r 10 /ultrasonic/$s/range sensor_msgs/msg/Range "{max_range: 4.0, range: 2.0}" &
done
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}, angular: {z: 0.3}}"
ros2 topic echo /safety/status
ros2 topic echo /cmd_vel_safe
# now restart us_front_left with range: 0.375 -> SLOW vx 0.2; range: 0.2 -> STOP_FRONT vx 0, wz 0.3
```

`use_sim_time:=false` matters here: with sim time and no `/clock`, time never advances
and the timer never fires. Note: restarting a `ros2 topic pub` takes longer than 0.5 s,
so you'll briefly see `STOP_NO_SENSOR_DATA` while it restarts. That's the staleness rule
doing its job.

In simulation: drive at a wall with teleop and watch `/safety/status`. The robot should
slow from 0.5 m and stop at about 0.25 m. Then rotate and reverse away.

## 7. Known limitations (honest list)

- **Rotation is always allowed.** The front corners are about √(0.48² + 0.25²) ≈ 0.54 m
  from the axle, so turning in place next to a wall can clip it. The ultrasonics don't
  see the sides.
- **Ultrasonic coverage.** The ~30° cones look straight ahead and behind. Obstacles to the
  side, or lower than the 8 cm sensor height, are not seen (the LiDAR/costmap has to
  handle those).
- **The gate does not use the LiDAR ranges**, only how old the scan is.
- **Hysteresis only on the stop.** A STOP_FRONT/STOP_REAR is released only when the gap is
  back above stop_distance + release_margin (0.05 m). Added after the first ultrasonic fault
  run: with ~1 cm noise at 0.25 m the state toggled STOP_FRONT/SLOW 14 times in 3 s. The
  OK/SLOW boundary at 0.50 m still has no hysteresis (it may log several lines; the command
  is smooth there because the scale is ~1).
- **The robot can't get closer than ~0.25 m head-on.** A Nav2 goal closer than that to a
  wall will never be reached.
- **Nav2 doesn't know about the gate.** It just sees the robot not moving. A long block
  ends in a Nav2 recovery or abort. That's acceptable, because the gate is a last resort,
  not the main way to avoid obstacles.
- Same process/host as Nav2: a machine-level crash takes the gate with it. A real robot
  would put this on separate hardware with a hardware e-stop.

## 8. Interview questions (with short answers)

1. *Why not just trust Nav2's costmap?* Defence in depth. The planner can be wrong
   (stale map, bad localisation, obstacle under the LiDAR plane) or dead (last command
   still running).
2. *Why does the gate publish from a timer?* Gazebo keeps executing the last Twist. If
   the gate only published when `/cmd_vel` arrived, a crashed planner would leave the
   robot moving.
3. *Why block only forward motion for a front obstacle?* So the robot can still escape by
   rotating or reversing. A full stop would trap it next to the obstacle.
4. *Why compare against receive time, not the header stamp?* Stamps can be zero, come
   from another clock, or be wrong. Receive time on our own clock measures what we care
   about: how fresh our information is.
5. *Show the stopping-distance maths.* v²/2a = 0.125 m, plus ~0.1 m latency travel, so
   0.225 m < 0.25 m.
6. *What happens if one front sensor dies?* Its age grows past 0.5 s, the oldest-age rule
   makes the front stale, so forward is blocked (`STOP_NO_SENSOR_DATA`). Reverse and
   rotation still work.
7. *Why is the relayed /scan reliable but the subscription best-effort?* Best-effort subs
   accept both kinds of publisher. Reliable subs (some Nav2/SLAM nodes) need a reliable
   publisher.
8. *What happens on a Gazebo reset (clock jumps back)?* Ages go negative, which counts as
   stale, so the robot stops. Fresh messages clear it.

## 9. Live-change ideas (if asked to modify it on the spot)

- Change `stop_distance` to 0.35 in the YAML, relaunch, and show the robot stops earlier
  (no code change).
- **Hysteresis:** only leave STOP_FRONT once the gap is above `stop_distance + 0.05`
  (keep the previous state, add a `clear_margin` param and one test).
- **Speed-dependent stop distance:** `stop = margin + v²/(2a) + v x latency`, so slower
  robots can get closer.
- **Use LiDAR ranges too:** take the minimum of the scan points in a ±30° front sector as
  another front gap.
- **Block rotation near obstacles:** if any side reading is < 0.1 m, also zero wz.
- Second fault: an "ultrasonic stuck" fault that freezes one sensor's value (needs a
  "value hasn't changed for N s" check).

## 10. Rebuild from scratch (checklist)

1. **Pure logic first** (`safety_logic.py`): a `SafetyParams` dataclass with five
   floats + `validate()`. `is_stale(age, timeout)` (None/NaN/negative/too old means
   stale). `slow_scale(gap)` (linear 0..1). `decide()` checking the rules in the table
   order. Return a `NamedTuple(vx, wz, state, reason)`.
2. **Tests next** (`test/test_safety_logic.py`): a helper `run(vx, wz, **overrides)` where
   everything is healthy by default. Then one test per row of the state table plus
   the boundary values. Use `sys.path.insert` so `import amr_safety` works without
   building.
3. **Gate node:** declare params by type (`Parameter.Type.DOUBLE`), build `SafetyParams`,
   validate. Subscriptions store `(value, now)`. The `/cmd_vel` subscription is reliable
   depth 10, sensors use `qos_profile_sensor_data`. A timer at `1/rate` does: compute
   ages, call `decide`, publish Twist + JSON String + Bool, and log on state change.
4. **Relay node:** sub `/scan_raw` (sensor QoS) and pub `/scan` (reliable, 10). Dropout =
   `manual or scheduled_window(now - first_scan)`. Drop the message if active. A SetBool
   service sets `manual` (false also cancels the schedule). Log on change.
5. **YAML** with both nodes' `ros__parameters`, decimals everywhere. **Launch** with
   `use_sim_time` and `safety_params` args, passing `{'use_sim_time': ParameterValue(...,
   value_type=bool)}`.
6. `setup.py` console_scripts `safety_gate`, `scan_relay`. `package.xml` exec_depends
   geometry_msgs, sensor_msgs, std_msgs, std_srvs, launch, launch_ros.
7. Build (`colcon build --packages-select amr_safety`), run pytest, then the smoke test
   in section 6.
