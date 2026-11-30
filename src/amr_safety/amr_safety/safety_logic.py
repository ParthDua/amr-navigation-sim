"""Safety decision logic: pure Python, no ROS.

The safety_gate node collects the latest command and sensor readings, works out how old
each one is, and calls decide() 20 times a second. decide() returns the velocity that
is safe to send to the wheels plus a state name and a human-readable reason.

Keeping the rules here (and not inside the node) means they can be unit-tested with
plain pytest, without starting ROS.

Rules, checked in this order (the first one that matches wins):
  1. LiDAR scan too old or never received -> full stop (vx = wz = 0). STOP_LIDAR_DROPOUT
  2. No fresh /cmd_vel                     -> output zero.                IDLE
  3. Moving forward (vx > 0):
       front ultrasonics stale             -> vx = 0, keep wz.            STOP_NO_SENSOR_DATA
       front gap < stop_distance           -> vx = 0, keep wz.            STOP_FRONT
       front gap < slow_distance           -> vx scaled down, keep wz.    SLOW
       otherwise, a fresh dynamic hold      -> vx = 0, keep wz.            WAIT_DYNAMIC
       (dynamic_obstacle_monitor predicts a moving obstacle across the path; a stale
       or missing hold is ignored: that monitor is an extra, not the core e-stop)
     Before 3: a fresh dynamic BACK-OFF (the obstacle would reach the robot even standing
       still) replaces a forward or turning command by a slow reverse (vx = -backoff_speed,
       wz = 0), checked like any reverse against the rear ultrasonics.   WAIT_BACKOFF
  4. Moving backward (vx < 0): the same three checks with the rear sensors
                                          (STOP_NO_SENSOR_DATA, STOP_REAR, SLOW).
  5. Otherwise                            -> pass the command through.   OK

Only the direction of travel towards the obstacle is blocked, so the robot can always
rotate or drive away from it.
"""

import math
from dataclasses import dataclass
from typing import NamedTuple, Optional

# State names. Every state that starts with "STOP_" means the gate is overriding the
# command for safety; IDLE just means nobody is asking the robot to move.
OK = 'OK'
SLOW = 'SLOW'
IDLE = 'IDLE'
STOP_FRONT = 'STOP_FRONT'
STOP_REAR = 'STOP_REAR'
STOP_LIDAR_DROPOUT = 'STOP_LIDAR_DROPOUT'
STOP_NO_SENSOR_DATA = 'STOP_NO_SENSOR_DATA'
# Not a STOP_ state: the robot waits for a moving obstacle to pass (not a hazard stop).
WAIT_DYNAMIC = 'WAIT_DYNAMIC'
WAIT_BACKOFF = 'WAIT_BACKOFF'      # the same, and the robot reverses out of the obstacle's way

ALL_STATES = (OK, SLOW, IDLE, STOP_FRONT, STOP_REAR, STOP_LIDAR_DROPOUT,
              STOP_NO_SENSOR_DATA, WAIT_DYNAMIC, WAIT_BACKOFF)


@dataclass
class SafetyParams:
    """Thresholds, in metres and seconds. The node fills these from config/safety.yaml."""

    stop_distance: float = 0.25   # gap (m) below which motion towards the obstacle is blocked
    slow_distance: float = 0.50   # gap (m) below which speed towards the obstacle is scaled
    scan_timeout: float = 0.5     # s; LiDAR older than this = dropout
    range_timeout: float = 0.5    # s; ultrasonic older than this = no data
    cmd_timeout: float = 0.5      # s; /cmd_vel older than this = nobody driving
    release_margin: float = 0.0   # m; once stopped, stay stopped until gap >= stop + this
    backoff_speed: float = 0.15   # m/s; reverse speed on a dynamic back-off

    def validate(self):
        """Raise ValueError if the numbers make no sense together."""
        if self.stop_distance <= 0.0:
            raise ValueError('stop_distance must be > 0')
        if self.slow_distance <= self.stop_distance:
            raise ValueError('slow_distance must be greater than stop_distance')
        if self.release_margin < 0.0:
            raise ValueError('release_margin must be >= 0')
        if self.backoff_speed < 0.0:
            raise ValueError('backoff_speed must be >= 0')
        for name in ('scan_timeout', 'range_timeout', 'cmd_timeout'):
            if getattr(self, name) <= 0.0:
                raise ValueError(f'{name} must be > 0')


class Decision(NamedTuple):
    """What decide() returns. It is a tuple, so `vx, wz, state, reason = decide(...)` works."""

    vx: float
    wz: float
    state: str
    reason: str


def is_stale(age: Optional[float], timeout: float) -> bool:
    """True if a reading is missing or too old to trust.

    age is None (never received) or infinite -> stale.
    age < 0 means the clock jumped backwards (e.g. simulation reset): we cannot tell how
    old the reading really is, so we also call it stale (fail-safe). The next message
    gets a fresh stamp and clears this.
    """
    if age is None or math.isnan(age):
        return True
    return age < 0.0 or age > timeout


def slow_scale(gap: float, params: SafetyParams) -> float:
    """Speed factor for the slow zone: 0 at stop_distance, 1 at slow_distance, linear between.

    Example with 0.25 / 0.50: gap 0.375 m (half way) -> 0.5, so 0.4 m/s becomes 0.2 m/s.
    """
    if gap >= params.slow_distance:
        return 1.0
    if gap <= params.stop_distance:
        return 0.0
    return (gap - params.stop_distance) / (params.slow_distance - params.stop_distance)


def _fmt(x: float) -> str:
    return f'{x:.2f}'


def _check_direction(cmd_vx: float, cmd_wz: float, gap: float, age: Optional[float],
                     side: str, stop_state: str, params: SafetyParams,
                     prev_state: Optional[str] = None, dynamic_hold: bool = False) -> Decision:
    """Apply the stale / stop / slow checks for one direction (side = 'front' or 'rear').

    Hysteresis: if the previous decision was this side's stop state, the stop is released only
    when the gap is back above stop_distance + release_margin. Without it, sensor noise around
    the threshold toggles STOP/SLOW every few cycles (seen in results/fault_ultrasonic).
    """
    if is_stale(age, params.range_timeout):
        return Decision(0.0, cmd_wz, STOP_NO_SENSOR_DATA,
                        f'{side} ultrasonics stale or missing')
    if gap < params.stop_distance:
        return Decision(0.0, cmd_wz, stop_state,
                        f'{side} obstacle {_fmt(gap)} m < stop {_fmt(params.stop_distance)} m')
    release = params.stop_distance + params.release_margin
    if prev_state == stop_state and gap < release:
        return Decision(0.0, cmd_wz, stop_state,
                        f'{side} obstacle {_fmt(gap)} m < release {_fmt(release)} m')
    if gap < params.slow_distance:
        scale = slow_scale(gap, params)
        return Decision(cmd_vx * scale, cmd_wz, SLOW,
                        f'{side} obstacle {_fmt(gap)} m, speed x{scale:.2f}')
    return Decision(cmd_vx, cmd_wz, OK, 'clear')


def decide(cmd_vx: float, cmd_wz: float, cmd_age: Optional[float],
           front_min: float, rear_min: float,
           scan_age: Optional[float], front_age: Optional[float],
           rear_age: Optional[float], params: SafetyParams,
           prev_state: Optional[str] = None, dynamic_hold: bool = False,
           dynamic_backoff: bool = False) -> Decision:
    """Turn the requested command into a safe one.

    cmd_vx, cmd_wz : requested forward (m/s) and turn (rad/s) speed from /cmd_vel
    cmd_age        : seconds since that command arrived (None = never)
    front_min      : closest gap seen by the front ultrasonics, metres (inf = nothing seen)
    rear_min       : same for the rear ultrasonics
    scan_age       : seconds since the last /scan arrived (None = never)
    front_age      : age of the OLDEST front ultrasonic reading (None = one never arrived)
    rear_age       : same for the rear
    prev_state     : the previous decision's state (for the stop hysteresis; None = no memory)
    dynamic_hold   : True if a FRESH dynamic hold is active (the node checks its age)
    dynamic_backoff: True if a FRESH dynamic back-off is active
    """
    # 1. LiDAR dropout: Nav2 and the costmap are blind, so nothing may move.
    if is_stale(scan_age, params.scan_timeout):
        if scan_age is None or math.isinf(scan_age):
            reason = 'no /scan received'
        else:
            reason = f'/scan is {_fmt(scan_age)} s old > {_fmt(params.scan_timeout)} s'
        return Decision(0.0, 0.0, STOP_LIDAR_DROPOUT, reason)

    # 2. No fresh command: Gazebo would keep running the last one, so send zero.
    if is_stale(cmd_age, params.cmd_timeout):
        return Decision(0.0, 0.0, IDLE, 'no fresh /cmd_vel')
    if not (math.isfinite(cmd_vx) and math.isfinite(cmd_wz)):
        return Decision(0.0, 0.0, IDLE, 'invalid /cmd_vel (NaN or inf)')

    # Dynamic back-off: reverse out of a moving obstacle's way (rear sensors still apply).
    if dynamic_backoff and cmd_vx >= 0.0:
        d = _check_direction(-params.backoff_speed, 0.0, rear_min, rear_age,
                             'rear', STOP_REAR, params, prev_state)
        if d.vx < 0.0:
            return Decision(d.vx, 0.0, WAIT_BACKOFF,
                            'moving obstacle would reach the robot standing still: backing off')
        return d

    # 3./4. Check only the side we are driving towards.
    if cmd_vx > 0.0:
        d = _check_direction(cmd_vx, cmd_wz, front_min, front_age,
                             'front', STOP_FRONT, params, prev_state)
        if dynamic_hold and d.vx > 0.0:
            return Decision(0.0, cmd_wz, WAIT_DYNAMIC,
                            'moving obstacle predicted across the path')
        return d
    if cmd_vx < 0.0:
        return _check_direction(cmd_vx, cmd_wz, rear_min, rear_age,
                                'rear', STOP_REAR, params, prev_state)

    # 5. Pure rotation (vx == 0) or standing still: always allowed.
    return Decision(cmd_vx, cmd_wz, OK, 'clear')


def is_stop_state(state: str) -> bool:
    """True for the states where the gate is overriding the command for safety."""
    return state.startswith('STOP_')


def range_reading_to_gap(value: float) -> Optional[float]:
    """Convert a sensor_msgs/Range value to a gap in metres, following REP 117.

    +inf -> nothing detected (inf).  -inf -> object closer than min_range (0.0).
    NaN  -> invalid reading: return None so the caller ignores it (the sensor then goes
            stale if it keeps sending NaN, which stops motion in that direction).
    """
    if math.isnan(value):
        return None
    if value == -math.inf:
        return 0.0
    return value
