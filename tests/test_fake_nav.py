"""Tests for the simulator's fake Nav2 (F3)."""
import math

import numpy as np
import pytest

fn = pytest.importorskip('mini_golf.devtools.sim.fake_nav')
world_mod = pytest.importorskip('mini_golf.devtools.sim.world')

KEEP = fn.ROBOT_RADIUS + fn.INFLATION_MARGIN


def snap(**kw):
    return world_mod.World(**kw).snapshot()


def min_clearance(path, circles):
    """Smallest distance from the path (sampled every cm) to any circle's edge."""
    best = math.inf
    for a, b in zip(path, path[1:]):
        for f in np.linspace(0, 1, max(2, int(math.dist(a, b) / 0.01))):
            p = (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
            best = min(best, min(math.dist(p, c[:2]) - c[2] for c in circles))
    return best


def test_plans_round_a_box():
    s = snap(boxes=[(1.5, 0.0, 0.3, 0.5)])
    path = fn.plan(s, (0.0, 0.0), (3.0, 0.0))
    assert path[0] == (0.0, 0.0) and path[-1] == (3.0, 0.0)
    assert min_clearance(path, [(1.5, 0.0, 0.3)]) >= KEEP - fn.CELL


def test_goal_inside_an_obstacle_or_unreachable_aborts():
    assert fn.plan(snap(boxes=[(2.0, 0.0, 0.3, 0.5)]), (0.0, 0.0), (2.0, 0.1)) is None
    assert fn.plan(snap(room=(-1.0, 4.0, -1.0, 1.0)), (0.0, 0.0), (5.0, 0.0)) is None


def test_the_ball_is_avoided_only_when_marked():
    s = snap(ball=(1.5, 0.0))
    straight = fn.plan(s, (0.0, 0.0), (3.0, 0.0))
    assert min_clearance(straight, [(1.5, 0.0, world_mod.BALL_RADIUS)]) < 0.05   # through it
    marked = fn.plan(s, (0.0, 0.0), (3.0, 0.0), ball_marked=(1.5, 0.0))
    assert min_clearance(marked, [(1.5, 0.0, world_mod.BALL_RADIUS)]) >= KEEP - fn.CELL


def test_path_has_few_corners():
    path = fn.plan(snap(), (0.0, 0.0), (3.0, 1.0))
    assert len(path) <= 3                     # open floor: straight there


def test_world_records_the_base_touching_the_ball():
    w = world_mod.World(ball=(0.1, 0.0))
    w.check_base_contact(1.0)
    assert (1.0, 'base touched ball') in w.events
    assert math.hypot(*w.snapshot()['ball'][:2]) == pytest.approx(world_mod.BASE_TOUCH)
