"""Unit tests for amr_evaluation.square_pattern (no ROS needed)."""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from amr_evaluation.square_pattern import command_at, square_segments, total_duration  # noqa: E402


def test_segments_for_two_laps():
    segs = square_segments(2.0, 0.3, 0.5, 2)
    assert len(segs) == 16                      # 2 laps x 4 sides x (drive + turn)
    assert segs[0] == pytest.approx((2.0 / 0.3, 0.3, 0.0))
    assert segs[1] == pytest.approx((math.pi, 0.0, 0.5))   # (pi/2) / 0.5 = pi seconds
    assert total_duration(segs) == pytest.approx(8 * (2.0 / 0.3 + math.pi))


def test_turn_segment_integrates_to_90_degrees():
    duration, _, wz = square_segments(1.0, 0.2, 0.7, 1)[1]
    assert duration * wz == pytest.approx(math.pi / 2)


def test_command_at():
    segs = square_segments(1.0, 0.5, 1.0, 1)    # drive 2 s, turn pi/2 s, ...
    assert command_at(segs, -1.0) == (0.0, 0.0)
    assert command_at(segs, 0.0) == (0.5, 0.0)
    assert command_at(segs, 1.99) == (0.5, 0.0)
    assert command_at(segs, 2.01) == (0.0, 1.0)
    assert command_at(segs, total_duration(segs) + 0.01) is None


@pytest.mark.parametrize('args', [(0.0, 0.3, 0.5, 1), (1.0, 0.0, 0.5, 1),
                                  (1.0, 0.3, -0.5, 1), (1.0, 0.3, 0.5, 0)])
def test_bad_arguments_raise(args):
    with pytest.raises(ValueError):
        square_segments(*args)
