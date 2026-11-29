"""Waypoint queue and blocked-waypoint policy (no ROS), so they can be unit-tested and explained.

The waypoint manager keeps a queue of REMAINING waypoints. The active one is popped off the
front. Runtime changes (add / remove / reorder) act on the remaining queue, so they never
disturb the goal currently being driven to (except removing the active one, which cancels it).

Blocked-waypoint policy, applied when Nav2 fails to reach a waypoint (planner finds no path,
controller gives up, or our goal timeout expires):
    retry : try again, up to max_retries extra attempts; after that, skip it
    skip  : give up on it at once and go to the next waypoint
    abort : stop the whole mission (and report it)
"""
from dataclasses import dataclass

POLICIES = ('retry', 'skip', 'abort')


@dataclass
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float


def decide_after_failure(policy: str, attempts: int, max_retries: int) -> str:
    """What to do after a FAILED attempt. attempts = attempts made so far (>= 1).

    Returns 'retry', 'skip' or 'abort'.
    """
    if policy not in POLICIES:
        raise ValueError(f'unknown policy {policy!r}; use one of {POLICIES}')
    if policy == 'abort':
        return 'abort'
    if policy == 'retry' and attempts <= max_retries:
        return 'retry'
    return 'skip'


class WaypointQueue:
    """Remaining waypoints, with Home kept last if return_home is set."""

    def __init__(self, waypoints, home_name='Home', return_home=True):
        self.home_name = home_name
        self.return_home = return_home
        self.items = list(waypoints)
        self._keep_home_last()

    def _keep_home_last(self):
        if not self.return_home:
            return
        homes = [w for w in self.items if w.name == self.home_name]
        others = [w for w in self.items if w.name != self.home_name]
        self.items = others + homes[:1]

    def names(self):
        return [w.name for w in self.items]

    def pop_next(self):
        return self.items.pop(0) if self.items else None

    def add(self, wp: Waypoint, index: int = -1):
        if any(w.name == wp.name for w in self.items):
            return False, f'a waypoint named {wp.name!r} is already queued'
        limit = len(self.items) - (1 if self._home_queued() else 0)
        if index < 0 or index > limit:
            index = limit          # append, but stay before Home
        self.items.insert(index, wp)
        return True, f'added {wp.name} at position {index}'

    def remove(self, name: str):
        before = len(self.items)
        self.items = [w for w in self.items if w.name != name]
        if len(self.items) == before:
            return False, f'{name!r} is not in the remaining queue'
        return True, f'removed {name}'

    def reorder(self, order):
        if sorted(order) != sorted(self.names()) or len(set(order)) != len(order):
            return False, (f'order must be a permutation of the remaining waypoints '
                           f'{self.names()}')
        by_name = {w.name: w for w in self.items}
        self.items = [by_name[n] for n in order]
        self._keep_home_last()
        return True, f'new order {self.names()}'

    def _home_queued(self):
        return self.return_home and bool(self.items) and self.items[-1].name == self.home_name
