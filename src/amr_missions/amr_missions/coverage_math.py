"""Coverage maths for a straight corridor: lane spacing, boustrophedon path, frames, stats.

Pure Python (no ROS) so it can be unit-tested with pytest and reused by the
coverage_planner and coverage_tracker nodes.

Symbols (all in metres unless noted):
    W  corridor width, wall to wall
    w  robot cleaning width (= robot body width)
    o  requested overlap fraction between adjacent lanes, 0 <= o < 1
    c  clearance between the robot's side and a wall
    U  usable width for lane CENTRES = W - 2c - w
    s  shift (centre-to-centre distance) between adjacent lanes
"""

import math
from dataclasses import dataclass

# Tolerance for float comparisons. 1e-9 m is far below anything physical,
# it only absorbs rounding error such as 0.9 / 0.45 = 2.0000000000000004.
EPS = 1e-9


@dataclass(frozen=True)
class LanePlan:
    """Result of compute_lanes(). Frozen so a plan cannot be changed by accident."""

    n_lanes: int
    shift: float            # s, centre-to-centre distance between adjacent lanes
    usable_width: float     # U, the band where lane centres may lie
    max_shift: float        # s_max, largest shift that still gives the requested overlap
    offsets: tuple          # d_i, lane centre distance from the LEFT wall
    actual_overlap: float   # 1 - s/w (0.0 if n_lanes == 1)


def compute_lanes(corridor_width: float, robot_width: float,
                  overlap: float, clearance: float) -> LanePlan:
    """Choose the fewest evenly spaced lanes that cover the corridor with at least `overlap`."""
    W, w, o, c = corridor_width, robot_width, overlap, clearance
    if W <= 0:
        raise ValueError(f'corridor_width must be > 0, got {W}')
    if w <= 0:
        raise ValueError(f'robot_width must be > 0, got {w}')
    if not 0.0 <= o < 1.0:
        raise ValueError(f'overlap must be in [0, 1), got {o}')
    if c < 0:
        raise ValueError(f'clearance must be >= 0, got {c}')

    # A lane centre must stay w/2 + c away from each wall, so remove that from both sides.
    U = W - 2 * c - w
    if U < -EPS:
        raise ValueError(
            f'corridor too narrow: W={W} < 2*clearance + robot_width = {2 * c + w}')

    # Overlapping by fraction o means adjacent lanes may be at most w*(1-o) apart.
    s_max = w * (1 - o)

    if U <= EPS:
        # The robot exactly fits: one lane in the middle of the corridor.
        return LanePlan(n_lanes=1, shift=0.0, usable_width=0.0, max_shift=s_max,
                        offsets=(W / 2,), actual_overlap=0.0)

    # ceil: U/s_max gaps rounded UP so no gap is wider than s_max.
    # +1:   n lanes have n-1 gaps between them (fence posts and fence panels).
    n = math.ceil(U / s_max - EPS) + 1
    # Spread the lanes evenly over U, so the real shift is <= s_max.
    s = U / (n - 1)
    offsets = tuple(c + w / 2 + i * s for i in range(n))
    return LanePlan(n_lanes=n, shift=s, usable_width=U, max_shift=s_max,
                    offsets=offsets, actual_overlap=1 - s / w)


def boustrophedon_waypoints(offsets, x_start: float,
                            x_end: float) -> list[tuple[float, float, float]]:
    """Lane start/end points in the corridor frame, alternating direction ("ox-turning").

    Corridor frame: x along the corridor, y = distance from the LEFT wall.
    Returns (x, y, heading) with heading 0.0 when moving +x and pi when moving -x.
    """
    if x_start == x_end:
        raise ValueError('x_start and x_end must differ (lane would have zero length)')
    points = []
    for i, y in enumerate(offsets):
        # Even lanes go start -> end, odd lanes come back end -> start.
        a, b = (x_start, x_end) if i % 2 == 0 else (x_end, x_start)
        heading = 0.0 if b > a else math.pi
        points.append((a, y, heading))
        points.append((b, y, heading))
    return points


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi] so headings compare and print sensibly."""
    return math.atan2(math.sin(angle), math.cos(angle))


def corridor_to_world(points, origin_x: float, origin_y: float,
                      corridor_yaw: float) -> list[tuple[float, float, float]]:
    """Convert corridor-frame (x, y_from_left, heading) to world (X, Y, yaw).

    The corridor origin is a point on the LEFT wall at x = 0, and corridor +x points
    along corridor_yaw. "Distance from the left wall" points to the RIGHT of travel,
    so its world direction is (sin(yaw), -cos(yaw)), not the usual left-hand +y.
    """
    cos_y, sin_y = math.cos(corridor_yaw), math.sin(corridor_yaw)
    world = []
    for x, y, heading in points:
        X = origin_x + x * cos_y + y * sin_y
        Y = origin_y + x * sin_y - y * cos_y
        world.append((X, Y, wrap_angle(corridor_yaw + heading)))
    return world


def coverage_stats(visit_counts) -> tuple[float, float]:
    """Return (coverage_pct, overlap_pct) from per-free-cell lane-pass counts.

    coverage_pct = cells seen at least once / all free cells.
    overlap_pct  = cells seen by 2+ distinct passes / cells seen at least once,
                   i.e. how much of the cleaned area was cleaned more than once.
    """
    counts = list(visit_counts)
    if not counts:
        return 0.0, 0.0
    covered = sum(1 for k in counts if k >= 1)
    if covered == 0:
        return 0.0, 0.0
    overlapped = sum(1 for k in counts if k >= 2)
    return 100.0 * covered / len(counts), 100.0 * overlapped / covered
