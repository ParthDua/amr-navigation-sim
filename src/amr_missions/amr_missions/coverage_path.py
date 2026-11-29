"""Lane-change manoeuvre for the coverage planner (pure Python, no ROS; see test_coverage_path.py).

Why a special manoeuvre: the robot body reaches 0.48 m AHEAD of the axle but only 0.12 m
BEHIND it, and the outer lanes are only (clearance + robot_width / 2) from the wall. A
differential-drive robot cannot move sideways, so to shift onto another lane it must turn
perpendicular to the lanes and drive. Facing a nearby wall is never possible (the 0.48 m front
overhang would hit it), so during a lane change the robot always FACES THE CORRIDOR MIDDLE, as seen from the TARGET lane:

    1. spin to face the corridor middle (perpendicular to the lanes),
    2. moving towards the middle: drive FORWARD by the lateral distance;
       moving towards a wall:     back UP by the lateral distance (rear overhang only 0.12 m),
    3. spin to the next lane's heading.

Turning in place at a lane: the front corners turn away from the nearest wall (it is behind the
robot's side), and the rear corners (0.30 m from the axle incl. footprint padding) stay clear if
the axle is at least ~0.40 m from the wall, i.e. clearance >= 0.15 m (task_c.yaml).
"""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def transition_steps(robot_xy, lane_start_xy, lane_heading, middle_xy,
                     shortfall=0.0, min_shift=0.05):
    """Steps that bring the robot from robot_xy onto a lane starting at lane_start_xy.

    middle_xy: any point on the corridor's centre line (decides which way is "the middle").
    Returns a list of ('spin', absolute_yaw), ('forward', distance) and ('backup', distance).
    - The lateral distance d is measured perpendicular to the lane (along-lane offsets are left
      to the lane follower, which starts at the lane start).
    - shortfall: move this much LESS (used for the outermost lanes so the rear stays outside the
      safety gate's rear stop distance; the follower corrects the few cm).
    - If |d| < min_shift there is no lateral move: just turn to the lane heading.
    """
    nx, ny = -math.sin(lane_heading), math.cos(lane_heading)      # left normal of the lane
    d = (lane_start_xy[0] - robot_xy[0]) * nx + (lane_start_xy[1] - robot_xy[1]) * ny
    if abs(d) < min_shift:
        return [('spin', wrap(lane_heading))]
    # Which side is the middle on, seen from the TARGET lane (along the normal)? Using the
    # target, not the robot: a robot on the centre line moving to an outer lane must face back
    # to the middle and reverse; deciding from the robot's own side made it face the wall when
    # it stood 1 mm off the measured centre (task_c_run5).
    m = (middle_xy[0] - lane_start_xy[0]) * nx + (middle_xy[1] - lane_start_xy[1]) * ny
    if abs(m) < 1e-6:            # target lane on the centre line (odd lane count): robot's side
        m = (middle_xy[0] - robot_xy[0]) * nx + (middle_xy[1] - robot_xy[1]) * ny
    if abs(m) < 1e-6:            # both on the centre line: face away from the lane, back up
        m = -d
    face_sign = 1.0 if m > 0 else -1.0
    face = math.atan2(face_sign * ny, face_sign * nx)
    towards_middle = (d > 0) == (m > 0)
    dist = max(abs(d) - shortfall, 0.0)
    return [('spin', wrap(face)),
            ('forward' if towards_middle else 'backup', dist),
            ('spin', wrap(lane_heading))]
