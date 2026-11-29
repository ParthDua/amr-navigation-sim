"""The open-loop square as a timetable (pure Python, unit-tested). Used by square_drive.

A square lap is 4 x (drive one side, turn left 90 degrees). Each step is a segment
(duration, vx, wz): hold that command for `duration` seconds.

    drive:  duration = side / speed          vx = speed, wz = 0
    turn:   duration = (pi / 2) / turn_rate  vx = 0,     wz = turn_rate

"Open loop" means nothing checks where the robot really is: the robot accelerates, slips
and turns a little more or less than commanded, so the real path is not a perfect square.
That doesn't matter for the EKF test: we compare each estimate against the ground truth of
whatever path the robot actually drove.
"""

import math


def square_segments(side, speed, turn_rate, laps):
    """List of (duration, vx, wz) segments for `laps` left-turning squares."""
    if side <= 0.0 or speed <= 0.0 or turn_rate <= 0.0 or laps < 1:
        raise ValueError('side, speed and turn_rate must be > 0 and laps >= 1')
    drive = (side / speed, speed, 0.0)
    turn = ((math.pi / 2.0) / turn_rate, 0.0, turn_rate)
    return [drive, turn] * (4 * int(laps))


def total_duration(segments):
    return sum(d for d, _, _ in segments)


def command_at(segments, t):
    """Command (vx, wz) at time t seconds after the start, or None when the pattern is over."""
    if t < 0.0:
        return 0.0, 0.0
    start = 0.0
    for duration, vx, wz in segments:
        if t < start + duration:
            return vx, wz
        start += duration
    return None
