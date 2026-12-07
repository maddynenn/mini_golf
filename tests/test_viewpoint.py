"""Tests for choosing where to stand to look for the ball (N3)."""
import math

import pytest

vp = pytest.importorskip('mini_golf.navigation.viewpoint')
ob = pytest.importorskip('mini_golf.world.obstacles')


def room(x0=-1.0, x1=6.0, y0=-3.0, y1=3.0, boxes=()):
    """Walls round the room, plus boxes (x0, y0, x1, y1) as solid rectangles."""
    g = ob.ObstacleGrid.empty(((x0 + x1) / 2, (y0 + y1) / 2), size=max(x1 - x0, y1 - y0) + 0.6)
    for r in range(g.height):
        for c in range(g.width):
            x, y = g.to_world(c, r)
            outside = not (x0 < x < x1 and y0 < y < y1)
            in_box = any(bx0 <= x <= bx1 and by0 <= y <= by1 for bx0, by0, bx1, by1 in boxes)
            g.static[r, c] = outside or in_box
    return g


def check(g, v, point, robot):
    """The spot is free, reachable, in range, and sees the point."""
    assert v is not None
    assert g.is_free(v.x, v.y, vp.clearance())
    assert vp.MIN_RANGE - 1e-6 <= math.dist((v.x, v.y), point) <= vp.MAX_RANGE + 1e-6
    assert vp.line_of_sight(g, (v.x, v.y), point)
    area = vp.reachable_area(g, robot[:2])
    col, row = g.to_cell(v.x, v.y)
    assert area[row, col]
    assert math.cos(v.yaw - math.atan2(point[1] - v.y, point[0] - v.x)) > 0.999   # faces it


def test_open_floor_in_range_stays_put():
    g = room()
    v = vp.choose_viewpoint(g, (2.0, 0.0), (0.0, 0.0, 0.0))
    assert (v.x, v.y) == (0.0, 0.0) and v.reason == 'already in view from here'


def test_too_far_drives_towards_it_not_past_it():
    g = room(x1=9.0)
    v = vp.choose_viewpoint(g, (5.0, 0.0), (0.0, 0.0, 0.0))
    check(g, v, (5.0, 0.0), (0.0, 0.0))
    assert v.x < 5.0 and abs(v.y) < 0.5                 # on the robot's side
    assert v.range == pytest.approx(vp.PREFERRED_RANGE, abs=0.6)


def test_ball_behind_a_box_is_seen_from_round_the_side():
    box = (1.8, -0.6, 2.2, 0.6)                        # 40 cm deep, 1.2 m wide
    g = room(boxes=[box])
    point = (3.0, 0.0)
    assert not vp.line_of_sight(g, (0.0, 0.0), point)
    v = vp.choose_viewpoint(g, point, (0.0, 0.0, 0.0))
    check(g, v, point, (0.0, 0.0))
    assert v.reason == 'best of the rings'


def test_ball_in_a_corner():
    g = room()
    point = (5.9, 2.9)                                 # right in the far corner, against both walls
    v = vp.choose_viewpoint(g, point, (0.0, 0.0, 0.0))
    check(g, v, point, (0.0, 0.0))


def test_last_seen_point_breaks_the_tie():
    box = (1.8, -0.6, 2.2, 0.6)
    g = room(boxes=[box])
    point = (3.0, 0.0)
    left = vp.choose_viewpoint(g, point, (0.0, 0.0, 0.0), last_seen=(2.5, 1.5))
    right = vp.choose_viewpoint(g, point, (0.0, 0.0, 0.0), last_seen=(2.5, -1.5))
    assert left.y > 0 > right.y


def test_closed_pen_has_no_viewpoint():
    # walls all round the point: nowhere outside sees in, nowhere inside is reachable
    pen = [(2.4, -0.7, 3.6, -0.6), (2.4, 0.6, 3.6, 0.7), (2.4, -0.7, 2.5, 0.7), (3.5, -0.7, 3.6, 0.7)]
    g = room(boxes=pen)
    assert vp.choose_viewpoint(g, (3.0, 0.0), (0.0, 0.0, 0.0)) is None


def test_unreachable_side_is_not_chosen():
    # a wall right across the room at x = 3: the point beyond it is seen only from
    # the far side, which the robot can't get to
    g = room(boxes=[(2.95, -3.0, 3.05, 3.0)])
    assert vp.choose_viewpoint(g, (4.0, 0.0), (0.0, 0.0, 0.0)) is None


def test_robot_squeezed_against_a_wall_still_gets_an_answer():
    # the robot's own cell doesn't fit the base: reachability isn't used to rule spots out
    g = room()
    assert vp.reachable_area(g, (-0.9, 0.0)) is None
    v = vp.choose_viewpoint(g, (2.0, 0.0), (-0.9, 0.0, 0.0))
    assert v is not None and math.dist((v.x, v.y), (2.0, 0.0)) <= vp.MAX_RANGE


def test_fast_enough():
    import time
    g = room(boxes=[(1.8, -0.6, 2.2, 0.6)])
    t = time.perf_counter()
    vp.choose_viewpoint(g, (3.0, 0.0), (0.0, 0.0, 0.0))
    assert time.perf_counter() - t < 1.0


def test_with_a_grid_from_the_simulated_lidar():
    """On the robot the grid holds only what the lidar saw: the near faces of the
    boxes, as thin arcs. A point behind a box must still be blocked, and the
    chosen spot see round it."""
    np = pytest.importorskip('numpy')
    world_mod = pytest.importorskip('mini_golf.devtools.sim.world')
    sensors = pytest.importorskip('mini_golf.devtools.sim.sensors')
    w = world_mod.World(room=(-1.0, 6.0, -3.0, 3.0), ball=None, pin=None,
                        boxes=[(2.0, 0.0, 0.25, 0.5)])       # round box at (2, 0), r 25 cm
    r = sensors.lidar_ranges(w)
    a = -math.pi + np.arange(sensors.LIDAR_BEAMS) * 2 * math.pi / sensors.LIDAR_BEAMS
    ok = np.isfinite(r) & (r < sensors.LIDAR_MAX)
    # the laser faces backwards (yaw pi) at the base's centre
    pts = np.stack([-r[ok] * np.cos(a[ok]), -r[ok] * np.sin(a[ok])], axis=1)
    g = ob.ObstacleGrid.empty((2.5, 0.0), size=8.0)
    g.add_points(pts, now=0.0)
    point = (2.8, 0.0)                                         # just behind the box
    assert not vp.line_of_sight(g, (0.0, 0.0), point)
    v = vp.choose_viewpoint(g, point, (0.0, 0.0, 0.0))
    check(g, v, point, (0.0, 0.0))
    # and in the simulated world itself (solid box), that line is clear of it too
    bx, by, br, _ = w.snapshot()['boxes'][0]
    for f in np.linspace(0, 1, 50):
        x, y = v.x + (point[0] - v.x) * f, v.y + (point[1] - v.y) * f
        assert math.hypot(x - bx, y - by) > br


def test_straight_path_only_for_odometry_driving():
    # a wall between the robot and the far side, with a gap at the top: Nav2 can
    # go round, odometry can't
    g = room(boxes=[(1.0, -3.0, 1.1, 1.5)])
    point = (3.0, 0.0)
    assert vp.choose_viewpoint(g, point, (0.0, -1.0, 0.0)) is not None
    v = vp.choose_viewpoint(g, point, (0.0, -1.0, 0.0), straight_path=True)
    if v is not None:
        assert g.segment_clear((0.0, -1.0), (v.x, v.y), vp.ROBOT_RADIUS)
