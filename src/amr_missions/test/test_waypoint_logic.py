import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from amr_missions.waypoint_logic import Waypoint, WaypointQueue, decide_after_failure  # noqa: E402


def q(*names, return_home=True):
    return WaypointQueue([Waypoint(n, 0.0, 0.0, 0.0) for n in names], return_home=return_home)


def test_policy_retry_then_skip():
    assert decide_after_failure('retry', 1, 2) == 'retry'
    assert decide_after_failure('retry', 2, 2) == 'retry'
    assert decide_after_failure('retry', 3, 2) == 'skip'


def test_policy_skip_and_abort():
    assert decide_after_failure('skip', 1, 5) == 'skip'
    assert decide_after_failure('abort', 1, 5) == 'abort'
    with pytest.raises(ValueError):
        decide_after_failure('panic', 1, 1)


def test_home_is_kept_last():
    assert q('Home', 'A', 'B').names() == ['A', 'B', 'Home']
    assert q('Home', 'A', return_home=False).names() == ['Home', 'A']


def test_add_goes_before_home():
    w = q('A', 'B', 'Home')
    ok, _ = w.add(Waypoint('D', 1, 2, 0))
    assert ok and w.names() == ['A', 'B', 'D', 'Home']
    ok, _ = w.add(Waypoint('E', 1, 2, 0), index=0)
    assert ok and w.names() == ['E', 'A', 'B', 'D', 'Home']
    ok, _ = w.add(Waypoint('A', 0, 0, 0))
    assert not ok                       # duplicate names refused


def test_remove():
    w = q('A', 'B', 'Home')
    assert w.remove('B')[0] and w.names() == ['A', 'Home']
    assert not w.remove('Z')[0]


def test_reorder():
    w = q('A', 'B', 'C', 'Home')
    ok, _ = w.reorder(['C', 'A', 'B', 'Home'])
    assert ok and w.names() == ['C', 'A', 'B', 'Home']
    ok, _ = w.reorder(['Home', 'B', 'A', 'C'])   # Home forced back to last
    assert ok and w.names() == ['B', 'A', 'C', 'Home']
    assert not w.reorder(['A', 'B'])[0]          # not a permutation
    assert not w.reorder(['A', 'A', 'B', 'C'])[0]


def test_pop_order():
    w = q('A', 'B', 'Home')
    assert [w.pop_next().name for _ in range(3)] == ['A', 'B', 'Home']
    assert w.pop_next() is None
