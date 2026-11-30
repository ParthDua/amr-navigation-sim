"""Moving-obstacle check: should the robot wait before crossing a moving obstacle's path?

Pure Python (no ROS), tested in test/test_dynamic_obstacles.py; dynamic_obstacle_monitor.py
wraps it. Nav2 treats everything in the costmap as static, so it happily drives into the path
of something that is moving across it. This module adds a simple prediction:

    1. FIND: LiDAR points that land on FREE cells of the static map (every cell within
       free_radius is free) are not explained by the map: something is there that was not
       there when the map was made.
    2. CLUSTER: neighbouring unexplained points (scan order, gap < cluster_gap) form one
       object; its centroid is one measurement.
    3. TRACK: each centroid is matched to the nearest existing track (within assoc_distance);
       the track's velocity is a smoothed finite difference. A track is MOVING once it has
       min_track_updates measurements, moving_speed <= speed <= max_speed, and it is at least
       min_travel away from where it was first seen.
    4. PREDICT: for each moving track, simulate the next `horizon` seconds: the robot drives
       straight ahead at sim_speed, the obstacle keeps its velocity (a disc of radius
       obstacle_radius + margin). If the robot footprint ever touches the disc -> CONFLICT,
       the robot should not drive forward now.
    5. CHOOSE: would the obstacle hit the robot even if it STOOD STILL (stand_radius, no
       margin)? If not -> HOLD on a conflict, else nothing. If it would (checked with or
       without a driving-on conflict: Nav2 may have stopped the robot), stopping cannot help;
       compare the smallest predicted clearance (min_clearance over the horizon) of:
         stand still | back off (reverse at backoff_speed) | drive on (sim_speed; only if
         the robot is IN the obstacle's lane: centre within lane_half_width of its line of
         motion)
       and take the best (ties -> stand): drive on = no hold, clear the lane; back off =
       BACK_OFF (the gate reverses; the rear ultrasonics still guard it); stand = HOLD.
       stand_radius (0.20) is smaller than obstacle_radius (0.30) because the centroid lies on
       the face the LiDAR sees: the box hardly reaches further towards the robot than that,
       only sideways along its motion (half its length, 0.2 m).
       History (design doc 08, "What went wrong"): "any footprint corner in the padded lane
       band -> drive on" fired 2 cm into the margin and the box hit the robot's side
       (task_a_run11); a 0.30 m standing-still disc reached past the real box (GIF runs);
       "hit standing still -> drive on" drove head-on into a box about to graze the nose
       (task_a_run15); holding let the box graze the nose of a robot that Nav2 had parked
       7 cm into its path (task_a_run17). Only backing off helps there.
    6. RELEASE DELAY: a hold ends only after `release_delay` s without a predicted conflict
       (HoldFilter), so a turning robot's changing prediction does not toggle it every scan.
       The back-off has its own HoldFilter with the same delay: it ends 0.5 s after the last
       scan that asked for it (about 7 cm more reverse), instead of toggling at the boundary.

Assumptions (honest limits): constant obstacle velocity over the horizon (a reversing obstacle
is predicted late), robot drives straight (a turning robot is checked again every scan), one
LiDAR plane (obstacles below 0.25 m are not tracked), the map must be good (map errors appear
as static clusters, which are ignored because they do not move).
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple


@dataclass
class DynParams:
    """All numbers in metres, seconds, m/s. The node fills these from config/safety.yaml."""

    free_radius: float = 0.15        # point is unexplained if all map cells within this are free
                                     # (used when the node builds the Grid)
    max_range: float = 4.0           # ignore LiDAR points further away
    cluster_gap: float = 0.20        # consecutive points closer than this = same object
    min_cluster_points: int = 3      # smaller clusters are noise
    assoc_distance: float = 0.5      # max jump of a track between two scans
    track_timeout: float = 1.0       # drop a track not seen for this long
    velocity_alpha: float = 0.4      # weight of the newest velocity sample (0..1)
    min_track_updates: int = 5       # measurements before a track may count as moving
    moving_speed: float = 0.10       # slower than this = static
    max_speed: float = 1.0           # faster than this = a matching error, not an object
    min_travel: float = 0.20         # net distance from where the track was first seen
    obstacle_radius: float = 0.30    # disc that covers the obstacle (0.4 m box: 0.28)
    margin: float = 0.15             # extra clearance in the prediction
    stand_radius: float = 0.20       # reach of the obstacle in the 'standing still' check
    backoff_speed: float = 0.15      # reverse speed assumed for the 'back off' choice
    lane_half_width: float = 0.45    # robot centre this close to the obstacle's line of motion
                                     # = the robot is IN its lane (exception 5)
    sim_speed: float = 0.35          # robot speed assumed in the prediction
    horizon: float = 5.0             # seconds simulated
    sim_dt: float = 0.1
    release_delay: float = 0.5       # s without conflict before a hold ends
    fp_x_min: float = -0.14          # robot footprint (padded), base_footprint frame
    fp_x_max: float = 0.50
    fp_half_width: float = 0.27


class Grid:
    """Occupancy grid (nav_msgs/OccupancyGrid layout: row-major, row 0 at origin y).

    `clear_radius`: a cell is CLEAR if every cell within that distance (a square of
    r = ceil(clear_radius / resolution) cells each side) is known and free. The mask is built
    once per map (two 1-D passes: rows, then columns), so checking a LiDAR point is one lookup.
    Checking 49 cells per point for 360 points in every scan took so much CPU in Python that
    the node's TF listener fell seconds behind (scratchpad probe, see design doc 06).
    """

    def __init__(self, data: Sequence[int], width: int, height: int, resolution: float,
                 origin_x: float, origin_y: float, clear_radius: float, free_below: int = 50):
        self.w, self.h = width, height
        self.res, self.ox, self.oy = resolution, origin_x, origin_y
        r = int(math.ceil(clear_radius / resolution - 1e-9))
        bad = [v < 0 or v >= free_below for v in data]          # unknown or occupied
        rows = [False] * (width * height)                        # bad within r along the row
        for j in range(height):
            b = j * width
            for i in range(width):
                rows[b + i] = any(bad[b + max(0, i - r):b + min(width, i + r + 1)])
        self.clear = [False] * (width * height)
        for j in range(height):
            j0, j1 = max(0, j - r), min(height - 1, j + r)
            for i in range(width):
                if j0 == j - r and j1 == j + r and 0 <= i - r and i + r < width:
                    self.clear[j * width + i] = not any(rows[jj * width + i]
                                                        for jj in range(j0, j1 + 1))
                # cells within r of the map edge stay False: unknown space beyond the edge

    def is_clear(self, x: float, y: float) -> bool:
        """True if the cell of (x, y) is clear (see class docstring); outside the map: False."""
        i = int(math.floor((x - self.ox) / self.res))
        j = int(math.floor((y - self.oy) / self.res))
        if i < 0 or j < 0 or i >= self.w or j >= self.h:
            return False
        return self.clear[j * self.w + i]


def unexplained_points(points: List[Optional[Tuple[float, float]]],
                       grid: Grid) -> List[Optional[Tuple[float, float]]]:
    """Same length as `points`: the point if it is on clear free map space, else None.

    Keeping None placeholders keeps the scan order, so clustering never joins two objects
    that are separated by explained (wall) points.
    """
    return [pt if pt is not None and grid.is_clear(pt[0], pt[1]) else None for pt in points]


def clusters(points: List[Optional[Tuple[float, float]]], p: DynParams) -> List[Tuple[float, float]]:
    """Centroids of runs of consecutive points (gap < cluster_gap, no None in between)."""
    out, cur = [], []

    def flush():
        if len(cur) >= p.min_cluster_points:
            out.append((sum(q[0] for q in cur) / len(cur), sum(q[1] for q in cur) / len(cur)))

    for pt in points:
        if pt is None or (cur and math.hypot(pt[0] - cur[-1][0], pt[1] - cur[-1][1])
                          >= p.cluster_gap):
            flush()
            cur = []
        if pt is not None:
            cur.append(pt)
    flush()
    return out


@dataclass
class Track:
    x: float
    y: float
    t: float                 # time of the last measurement
    vx: float = 0.0
    vy: float = 0.0
    updates: int = 1
    id: int = 0
    x0: Optional[float] = None    # first position (set on creation)
    y0: Optional[float] = None

    def __post_init__(self):
        if self.x0 is None:
            self.x0, self.y0 = self.x, self.y

    def travel(self) -> float:
        return math.hypot(self.x - self.x0, self.y - self.y0)

    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


@dataclass
class Tracker:
    p: DynParams
    tracks: List[Track] = field(default_factory=list)
    next_id: int = 0

    def update(self, centroids: List[Tuple[float, float]], t: float) -> List[Track]:
        """Match centroids to tracks (greedy, nearest predicted position first)."""
        self.tracks = [tr for tr in self.tracks if t - tr.t <= self.p.track_timeout]
        pairs = []
        for ci, (cx, cy) in enumerate(centroids):
            for ti, tr in enumerate(self.tracks):
                dt = t - tr.t
                d = math.hypot(cx - (tr.x + tr.vx * dt), cy - (tr.y + tr.vy * dt))
                if d <= self.p.assoc_distance:
                    pairs.append((d, ci, ti))
        used_c, used_t = set(), set()
        for _, ci, ti in sorted(pairs):
            if ci in used_c or ti in used_t:
                continue
            used_c.add(ci)
            used_t.add(ti)
            tr, (cx, cy) = self.tracks[ti], centroids[ci]
            dt = t - tr.t
            if dt > 1e-6:
                a = self.p.velocity_alpha if tr.updates > 1 else 1.0   # first sample: take it
                tr.vx = a * (cx - tr.x) / dt + (1 - a) * tr.vx
                tr.vy = a * (cy - tr.y) / dt + (1 - a) * tr.vy
            tr.x, tr.y, tr.t = cx, cy, t
            tr.updates += 1
        for ci, (cx, cy) in enumerate(centroids):
            if ci not in used_c:
                self.tracks.append(Track(cx, cy, t, id=self.next_id))
                self.next_id += 1
        return self.tracks

    def moving(self) -> List[Track]:
        """Tracks that are really moving: seen often enough, plausible speed, and they have
        actually gone somewhere. Static clutter seen from a moving robot (corners, door edges)
        jitters and can show a large finite-difference speed, but it does not travel."""
        p = self.p
        return [tr for tr in self.tracks
                if tr.updates >= p.min_track_updates and p.moving_speed <= tr.speed() <= p.max_speed
                and tr.travel() >= p.min_travel]


def _footprint_corners(x, y, yaw, p: DynParams):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * fx - s * fy, y + s * fx + c * fy)
            for fx in (p.fp_x_min, p.fp_x_max) for fy in (-p.fp_half_width, p.fp_half_width)]


def footprint_distance(x, y, yaw, cx, cy, p: DynParams) -> float:
    """Distance from the point (cx, cy) to the robot footprint at (x, y, yaw); 0 inside."""
    dx, dy = cx - x, cy - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy        # point in the robot frame
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    qx = max(p.fp_x_min - lx, 0.0, lx - p.fp_x_max)
    qy = max(abs(ly) - p.fp_half_width, 0.0)
    return math.hypot(qx, qy)


def footprint_hits_disc(x, y, yaw, cx, cy, r, p: DynParams) -> bool:
    """Does the robot footprint at (x, y, yaw) touch the disc (cx, cy, r)?"""
    return footprint_distance(x, y, yaw, cx, cy, p) < r


def conflict(x, y, yaw, tr: Track, p: DynParams, speed: Optional[float] = None,
             radius: Optional[float] = None) -> Optional[float]:
    """Seconds until the predicted contact, else None.

    Robot drives straight at `speed` (default sim_speed; 0 = standing still); the obstacle is
    a disc of `radius` (default obstacle_radius + margin) moving at the track's velocity.
    """
    v = p.sim_speed if speed is None else speed
    r = p.obstacle_radius + p.margin if radius is None else radius
    n = int(round(p.horizon / p.sim_dt))
    for k in range(n + 1):
        t = k * p.sim_dt
        rx = x + v * t * math.cos(yaw)
        ry = y + v * t * math.sin(yaw)
        if footprint_hits_disc(rx, ry, yaw, tr.x + tr.vx * t, tr.y + tr.vy * t, r, p):
            return t
    return None


def min_clearance(x, y, yaw, tr: Track, p: DynParams, speed: float, radius: float) -> float:
    """Smallest gap (m) between the footprint and the obstacle disc over the horizon; < 0 = contact.

    Same motion model as conflict(): robot straight at `speed`, obstacle at constant velocity.
    """
    n = int(round(p.horizon / p.sim_dt))
    best = math.inf
    for k in range(n + 1):
        t = k * p.sim_dt
        rx = x + speed * t * math.cos(yaw)
        ry = y + speed * t * math.sin(yaw)
        d = footprint_distance(rx, ry, yaw, tr.x + tr.vx * t, tr.y + tr.vy * t, p) - radius
        best = min(best, d)
    return best


def in_lane(x, y, tr: Track, p: DynParams) -> bool:
    """Is the robot centre within lane_half_width of the obstacle's line of motion?"""
    v = tr.speed()
    if v <= 0.0:
        return False
    return abs((x - tr.x) * -tr.vy / v + (y - tr.y) * tr.vx / v) < p.lane_half_width


def hold_decision(x, y, yaw, moving: List[Track], p: DynParams):
    """(hold, back_off, reason) for the robot at (x, y, yaw) given the moving tracks.

    hold: do not drive forward now. back_off: also reverse slowly (see step 5).
    """
    for tr in moving:
        t = conflict(x, y, yaw, tr, p)
        where = (f'track {tr.id} at ({tr.x:.2f}, {tr.y:.2f}) moving '
                 f'({tr.vx:.2f}, {tr.vy:.2f}) m/s')
        # Checked even without a driving-on conflict: Nav2 may itself have stopped the robot
        # in the obstacle's path (task_a_run17), and then "if driving on" is not what happens.
        stand = min_clearance(x, y, yaw, tr, p, 0.0, p.stand_radius)
        if stand >= 0.0:
            if t is None:
                continue
            return True, False, f'{where}: contact in {t:.1f} s if driving on'
        # Standing still would be hit too: take the choice that keeps the most clearance.
        options = {'stand': stand,
                   'back': min_clearance(x, y, yaw, tr, p, -p.backoff_speed, p.stand_radius)}
        if in_lane(x, y, tr, p):
            options['go'] = min_clearance(x, y, yaw, tr, p, p.sim_speed, p.stand_radius)
        best = max(options, key=options.get)       # ties: the first one, i.e. stand
        if best == 'go':
            continue                                # in its lane: drive on and clear it
        if best == 'back':
            return True, True, f'{where}: would reach the robot standing still, backing off'
        return True, False, f'{where}: would reach the robot standing still, nothing better'
    return False, False, 'no predicted conflict'


@dataclass
class HoldFilter:
    """Hold at once on a conflict; release only after `release_delay` s without one."""
    release_delay: float
    hold: bool = False
    t_clear: Optional[float] = None      # first time of the current run of "no conflict"

    def update(self, raw: bool, t: float) -> bool:
        if raw:
            self.hold, self.t_clear = True, None
        elif self.hold:
            if self.t_clear is None:
                self.t_clear = t
            if t - self.t_clear >= self.release_delay:
                self.hold, self.t_clear = False, None
        return self.hold
