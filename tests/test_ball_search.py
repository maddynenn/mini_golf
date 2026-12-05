"""Tests for the ball search from a hint (P6): the pure parts."""
import math

import pytest

bs = pytest.importorskip('mini_golf.perception.ball_search')
tracker = pytest.importorskip('mini_golf.perception.tracker')
ob = pytest.importorskip('mini_golf.world.obstacles')


def test_hint_from_a_lost_track_spreads_with_the_unseen_roll():
    t = tracker.Track('lost', [(0.0, 1.0, 0.0), (0.5, 1.5, 0.0)], (1.5, 0.0), (0.6, 0.0), (3.5, 0.0), 2.0)
    h = bs.hint_from_track(t)
    assert h.rest == (3.5, 0.0) and h.last_seen == (1.5, 0.0)
    assert h.spread == pytest.approx(bs.SPREAD_PER_M * 2.0)
    stopped = tracker.Track('stopped', [(0.0, 1.0, 0.0)], (1.0, 0.0), (0, 0), (1.0, 0.0), 1.0)
    assert bs.hint_from_track(stopped).spread == bs.MIN_SPREAD


def test_search_points_rest_first_then_on_the_way_then_a_ring():
    h = bs.Hint((3.0, 0.0), (1.0, 0.0), 0.5)
    pts = bs.search_points(h)
    assert pts[0] == (3.0, 0.0) and pts[1] == pytest.approx((2.0, 0.0))
    ring = pts[2:]
    assert len(ring) == bs.RING_POINTS
    assert all(math.dist(p, h.rest) == pytest.approx(0.5) for p in ring)
    # last seen close to the rest: no half-way point
    assert len(bs.search_points(bs.Hint((3.0, 0.0), (2.9, 0.0), 0.5))) == 1 + bs.RING_POINTS


def test_visible_by_range_and_line_of_sight():
    assert bs.visible((0.0, 0.0), (2.0, 0.0))
    assert not bs.visible((0.0, 0.0), (5.0, 0.0))
    g = ob.ObstacleGrid.empty((1.5, 0.0), size=6.0)
    g.add_points([(1.0, y / 20) for y in range(-6, 7)], now=0.0)       # a wall across the way
    assert not bs.visible((0.0, 0.0), (2.0, 0.0), g)
    assert bs.visible((0.0, 0.0), (2.0, 1.5), g)
