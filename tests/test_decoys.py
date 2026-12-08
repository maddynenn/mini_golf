"""Tests for remembering ball-like things that aren't the ball (R4)."""
from types import SimpleNamespace

import pytest

decoys = pytest.importorskip('mini_golf.perception.decoys')
np = pytest.importorskip('numpy')


def node():
    logs = []
    return SimpleNamespace(get_logger=lambda: SimpleNamespace(info=logs.append), logs=logs)


def test_remembers_what_is_not_the_ball_once():
    n = node()
    added = decoys.remember(n, [(1.5, -0.7, 5), (0.6, 0.55, 5), (1.07, 0.08, 3)], ball=(1.5, -0.7))
    assert added == [(0.6, 0.55), (1.07, 0.08)]
    assert decoys.remember(n, [(0.62, 0.56, 4)], ball=(1.5, -0.7)) == []      # the same one
    assert decoys.near(n, (0.6, 0.57)) and not decoys.near(n, (1.5, -0.7))
    assert len(n.logs) == 1


def test_nothing_learned_without_a_ball():
    n = node()
    assert decoys.remember(n, [(0.6, 0.55)], ball=None) == [] and decoys.known(n) == []


def test_exclusions_cover_the_floor_only():
    n = node()
    decoys.remember(n, [(0.6, 0.55)], ball=(1.5, -0.7))
    (e,) = decoys.exclusions(n)
    assert (e.x, e.y) == (0.6, 0.55)
    assert np.interp(0.02, e.heights, e.radii) == pytest.approx(decoys.RADIUS)   # a ball's centre
    assert np.interp(0.5, e.heights, e.radii) == 0.0                             # nothing higher


def test_nothing_is_learned_next_to_the_pin():
    n = node()
    assert decoys.remember(n, [(2.47, -0.05), (3.1, 0.5)], ball=(1.5, -0.7), pin=(2.5, 0.0)) == [(3.1, 0.5)]


def test_things_by_the_pin_are_kept_as_slivers_not_decoys():
    n = node()
    decoys.remember(n, [(2.47, -0.05), (3.1, 0.5)], ball=(1.5, -0.7), pin=(2.5, 0.0))
    assert decoys.pin_slivers(n) == [(2.47, -0.05)] and decoys.known(n) == [(3.1, 0.5)]
    decoys.forget_pin_slivers(n)
    assert decoys.pin_slivers(n) == []
