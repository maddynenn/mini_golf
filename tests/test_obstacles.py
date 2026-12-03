"""Tests for the obstacle map (F2)."""
import math

import numpy as np
import pytest

ob = pytest.importorskip('mini_golf.world.obstacles')


def room(size=4.0):
    """A 4 x 4 m grid centred on the origin with walls round the edge."""
    g = ob.ObstacleGrid.empty((0.0, 0.0), size=size)
    g.static[0, :] = g.static[-1, :] = g.static[:, 0] = g.static[:, -1] = True
    return g


def test_cells_round_trip():
    g = room()
    c, r = g.to_cell(0.31, -0.42)
    x, y = g.to_world(c, r)
    assert abs(x - 0.31) <= g.resolution / 2 and abs(y + 0.42) <= g.resolution / 2


def test_distance_and_free_near_walls():
    g = room()
    assert g.distance_to_obstacle(0.0, 0.0) == pytest.approx(1.95, abs=0.06)
    assert g.is_free(0.0, 0.0, clearance=1.0)
    assert not g.is_free(1.8, 0.0, clearance=0.3)            # 0.15 m from the wall
    assert g.distance_to_obstacle(10.0, 10.0) == math.inf      # outside the grid


def test_lidar_marks_and_clearing():
    g = room()
    g.add_points([(1.0, 0.0), (1.0, 0.1)], now=0.0)
    assert not g.is_free(1.0, 0.0)
    # a later beam from the origin to 1.5 m passes through (1.0, 0) -> cleared
    g.clear_rays((0.0, 0.0), [(1.5, 0.0)])
    assert g.is_free(1.0, 0.0) and not g.is_free(1.0, 0.1)
    # the end of a beam is kept (it hit something there)
    g.add_points([(1.5, 0.0)], now=1.0)
    g.clear_rays((0.0, 0.0), [(1.5, 0.0)])
    assert not g.is_free(1.5, 0.0)


def test_old_marks_are_forgotten_but_walls_stay():
    g = room()
    g.add_points([(1.0, 0.0)], now=0.0)
    g.forget_old(now=ob.SEEN_MAX_AGE + 1)
    assert g.is_free(1.0, 0.0) and not g.is_free(1.98, 0.0)


def test_ignored_disc_is_not_an_obstacle():
    g = room()
    g.add_points([(1.0, 0.0), (1.02, 0.02)], now=0.0)          # the pin
    g.ignore_disc(1.0, 0.0, 0.1)
    assert g.is_free(1.0, 0.0)
    g.clear_ignored()
    assert not g.is_free(1.0, 0.0)


def test_segment_clear_round_a_box():
    g = room()
    g.add_points([(0.0, y) for y in np.arange(-0.2, 0.21, 0.05)], now=0.0)
    assert not g.segment_clear((-1.0, 0.0), (1.0, 0.0), radius=0.05)
    assert g.segment_clear((-1.0, 0.6), (1.0, 0.6), radius=0.05)
    assert not g.segment_clear((-1.0, 0.3), (1.0, 0.3), radius=0.15)   # too wide


def test_ray_cast_hits_a_wall_with_the_right_normal():
    g = room()
    d, p, n = g.ray_cast((0.0, 0.0), 0.0, max_range=5.0, radius=0.02)
    assert d == pytest.approx(1.95 - 0.02, abs=0.06)
    assert n[0] == pytest.approx(-1.0, abs=0.2)                  # points back into the room
    d, p, n = g.ray_cast((0.0, 0.0), math.pi / 2, max_range=1.0)
    assert d == 1.0 and n is None                                # nothing within range


def test_copy_is_independent():
    g = room()
    h = g.copy()
    h.add_points([(0.5, 0.5)], now=0.0)
    assert g.is_free(0.5, 0.5) and not h.is_free(0.5, 0.5)


def test_from_occupancy_uses_the_map_threshold():
    data = [0, 0, 100, -1, 70, 10]
    g = ob.ObstacleGrid.from_occupancy(data, 3, 2, 0.1, (0.0, 0.0))
    assert g.static.tolist() == [[False, False, True], [False, True, False]]


def test_draw_makes_a_picture():
    g = room()
    g.add_points([(1.0, 0.0)], now=0.0)
    img = ob.draw(g, robot=(0.0, 0.0, 0.0), points=[(0.5, 0.5)])
    assert img.shape == (g.height * 4, g.width * 4, 3)


def test_crop_keeps_positions():
    g = room()
    g.add_points([(1.0, 0.5)], now=0.0)
    c = g.crop((1.0, 0.5), 1.0)
    assert c.width == c.height == 20
    assert not c.is_free(1.0, 0.5) and c.is_free(0.7, 0.2)
