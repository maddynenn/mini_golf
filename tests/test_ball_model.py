"""Tests for the ball roll model (G1)."""
import math
import time

import pytest

bm = pytest.importorskip('mini_golf.game.ball_model')
ob = pytest.importorskip('mini_golf.world.obstacles')

P = bm.DEFAULT_PARAMS


def room(x0=-1.0, x1=5.0, y0=-2.0, y1=2.0, res=0.02):
    """A grid with walls along the room's edges."""
    g = ob.ObstacleGrid.empty(((x0 + x1) / 2, (y0 + y1) / 2), size=max(x1 - x0, y1 - y0) + 0.4,
                              resolution=res)
    rows, cols = g.static.shape
    for r in range(rows):
        for c in range(cols):
            x, y = g.to_world(c, r)
            if not (x0 < x < x1 and y0 < y < y1):
                g.static[r, c] = True
    return g


ROOM = room()


def test_straight_roll_goes_v_squared_over_2a():
    path = bm.simulate(ROOM, (0.0, 0.0), (1.2, 0.0))
    assert not path.hit_target and not path.contacts
    assert path.rest[0] == pytest.approx(1.2 ** 2 / (2 * P.decel), abs=0.01)
    assert path.time == pytest.approx(1.2 / P.decel, abs=0.05)


def test_no_grid_means_open_floor():
    path = bm.simulate(None, (0.0, 0.0), bm.launch_velocity(1.0, math.pi / 2))
    assert path.rest == pytest.approx((0.0, 1.0 / (2 * P.decel)), abs=0.01)


def test_bounce_off_a_wall_angle_in_equals_angle_out():
    # 45 degrees into the wall at y = 2 from (0, 0)
    v = bm.launch_velocity(2.5, math.radians(45))
    path = bm.simulate(ROOM, (0.0, 0.0), v)
    assert len(path.contacts) == 1
    cx, cy = path.contacts[0]
    assert cy == pytest.approx(2.0 - P.ball_radius, abs=0.03)
    # after the bounce it heads down-right at about -45 degrees
    after = [p for p in path.points if p[0] > cx + 0.1]
    a = math.atan2(after[-1][1] - cy, after[-1][0] - cx)
    assert math.degrees(a) == pytest.approx(-45, abs=5)
    # and it kept only some of its speed: it stops short of where it would without the wall
    free = 2.5 ** 2 / (2 * P.decel)
    travelled = math.hypot(cx, cy) + math.hypot(path.rest[0] - cx, path.rest[1] - cy)
    assert travelled < free


def test_hits_the_target():
    path = bm.simulate(ROOM, (0.0, 0.0), (1.5, 0.0), target=(2.0, 0.03), target_radius=0.033)
    assert path.hit_target
    assert path.rest[0] == pytest.approx(2.0 - math.sqrt((0.033 + P.ball_radius) ** 2 - 0.03 ** 2), abs=0.01)
    assert path.closest <= 0.033 + P.ball_radius


def test_misses_the_target_and_reports_how_close():
    path = bm.simulate(ROOM, (0.0, 0.0), (1.5, 0.0), target=(2.0, 0.2))
    assert not path.hit_target and path.closest == pytest.approx(0.2, abs=0.005)


def test_too_slow_to_reach_the_target():
    path = bm.simulate(ROOM, (0.0, 0.0), (0.8, 0.0), target=(2.0, 0.0))
    assert not path.hit_target
    assert path.closest == pytest.approx(2.0 - 0.8 ** 2 / (2 * P.decel), abs=0.02)


def test_never_ends_inside_a_wall():
    for a in range(0, 360, 15):
        path = bm.simulate(ROOM, (4.5, 1.5), bm.launch_velocity(3.0, math.radians(a)))
        assert ROOM.distance_to_obstacle(*path.rest) >= P.ball_radius - 0.011


def test_start_inside_an_obstacle_does_not_move():
    path = bm.simulate(ROOM, (5.1, 0.0), (1.0, 0.0))        # in the wall band x > 5
    assert path.rest == (5.1, 0.0) and path.time == 0.0


def test_round_a_corner_with_a_bank_shot():
    # a wall across the room at x = 2 from y = -2 up to 0.5: the target behind it
    g = room()
    for r in range(g.height):
        for c in range(g.width):
            x, y = g.to_world(c, r)
            if 1.95 < x < 2.05 and y < 0.5:
                g.static[r, c] = True
    target = (3.0, -1.0)
    straight = bm.simulate(g, (0.0, -1.0), (2.0, 0.0), target=target)
    assert not straight.hit_target and straight.contacts       # hits the wall
    # Off the top wall (y = 2) and over the end of the wall: the mirror image of
    # the target in y = 2 is (3, 5), so aim near atan2(6, 3) = 63.4 deg.
    hits = [a / 4 for a in range(55 * 4, 75 * 4)
            if bm.simulate(g, (0.0, -1.0), bm.launch_velocity(4.0, math.radians(a / 4)),
                           target=target).hit_target]
    assert hits, 'no bank shot found'
    assert min(abs(a - 63.4) for a in hits) < 2.0


def test_matches_the_simulator_physics():
    """The game's model and the simulator's world (written separately) agree."""
    world_mod = pytest.importorskip('mini_golf.devtools.sim.world')
    w = world_mod.World(room=(-1.0, 5.0, -2.0, 2.0), ball=(0.0, 0.0), pin=None)
    v = bm.launch_velocity(2.2, math.radians(30))
    w.roll_ball(*v)
    t = 0.0
    while w.ball_moving() and t < 30:
        w.step(0.002, t, False)
        t += 0.002
    sim_rest = w.snapshot()['ball'][:2]
    params = P._replace(decel=world_mod.ROLL_DECEL, restitution=world_mod.RESTITUTION)
    path = bm.simulate(ROOM, (0.0, 0.0), v, params=params)
    assert path.rest == pytest.approx(sim_rest, abs=0.06)


def test_fast_enough_for_shot_planning():
    start = time.perf_counter()
    n = 100
    for k in range(n):
        bm.simulate(ROOM, (0.0, 0.0), bm.launch_velocity(2.0, math.radians(k * 3.6)), target=(3.0, 1.0))
    per_shot = (time.perf_counter() - start) / n
    assert per_shot < 0.01, f'{per_shot * 1000:.1f} ms per shot'
