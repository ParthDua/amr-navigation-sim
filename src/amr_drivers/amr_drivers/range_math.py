"""Ultrasonic range maths (no ROS), unit-tested."""
import math


def closest_range(points, min_range: float, max_range: float) -> float:
    """Closest finite point distance, clamped to [min_range, max_range]; max_range if none."""
    best = math.inf
    for x, y, z in points:
        d = math.sqrt(x * x + y * y + z * z)
        if math.isfinite(d) and d < best:
            best = d
    if not math.isfinite(best) or best > max_range:
        return max_range
    return max(best, min_range)
