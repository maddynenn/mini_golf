"""R3 fix: the approach goes on with odometry when the ball comes in under the
robot's body (the tucked arm) and the body mask hides it."""
import math
import os
import sys
from types import SimpleNamespace

import pytest

ap = pytest.importorskip('mini_golf.navigation.approach')
club = pytest.importorskip('mini_golf.manipulation.club')
arm = pytest.importorskip('mini_golf.manipulation.arm')
goal = pytest.importorskip('mini_golf.navigation.goal')
sys.path.insert(0, os.path.dirname(__file__))


def test_predict_ball_follows_odometry():
    # R3 look 3 -> 4: the ball at (0.415, -0.853), then 22.8 cm forward
    assert ap.predict_ball((0.415, -0.853), (0, 0, 0), (0.228, 0, 0)) == pytest.approx((0.187, -0.853))
    p = ap.predict_ball((1.0, 0.0), (0, 0, 0), (0, 0, math.pi / 2))
    assert p == pytest.approx((0.0, -1.0), abs=1e-9)
    then = (0.88, -0.22, 0.52)
    now = (0.88 + 0.2 * math.cos(0.52), -0.22 + 0.2 * math.sin(0.52), 0.52)
    assert ap.predict_ball((0.4, -0.85), then, now) == pytest.approx((0.2, -0.85))


class Robot:
    """A base in odom, a still ball in odom, a camera that can't see the ball
    when it is within hide_x of the base along x (base_link)."""

    def __init__(self, ball_base, yaw_off=0.0, hide_x=0.3, hidden_flag=True, decoys=()):
        self.pose = [0.0, 0.0, 0.0]
        self.ball = ball_base                       # odom == base_link at the start
        self.decoys = list(decoys)                  # other ball-like things, in odom
        self.hide_x, self.hidden_flag = hide_x, hidden_flag
        self.yaw_off = yaw_off
        self.moves = []

    def base(self, p=None):
        p = self.pose if p is None else p
        return ap.predict_ball(self.ball, (0, 0, 0), p)

    def hidden(self, b):
        return b[0] < self.hide_x

    def measure(self, node, hint, radius, exclude=()):
        b = self.base()
        if self.hidden(b) or math.dist(b, hint) > radius:
            return None
        return b

    def elsewhere(self, node, exclude):
        places = [b for b in [self.base()] if not self.hidden(b)]
        places += [ap.predict_ball(d, (0, 0, 0), self.pose) for d in self.decoys]
        places = [(x, y, 5) for x, y in places]
        return ((places[0][0], places[0][1]) if len(places) == 1 else None), places

    def move(self, node, kind, value):
        self.moves.append((kind, value))
        x, y, a = self.pose
        if kind == 'rotate_mobile_base':
            self.pose[2] = a + value
        else:
            self.pose[0], self.pose[1] = x + value * math.cos(a), y + value * math.sin(a)


@pytest.fixture
def run(monkeypatch):
    def go(robot, hint=None, **kw):
        node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=print, warn=print, error=print),
                               switch_to_position_mode=lambda: None)
        monkeypatch.setattr(arm, 'is_tucked', lambda n: True)
        monkeypatch.setattr(arm, 'joint_positions', lambda n: {'wrist_extension': 0.2})
        monkeypatch.setattr(goal, 'world_pose', lambda n, f: tuple(robot.pose))
        monkeypatch.setattr(ap, '_odom', lambda n: tuple(robot.pose))
        monkeypatch.setattr(ap, '_measure', robot.measure)
        monkeypatch.setattr(ap, '_base_move', robot.move)
        monkeypatch.setattr(ap, '_candidates', lambda n, e: [])
        monkeypatch.setattr(ap, '_head', lambda n: None)
        monkeypatch.setattr(ap, '_hidden', lambda n, b: robot.hidden_flag and robot.hidden(b))
        monkeypatch.setattr(ap, '_elsewhere', robot.elsewhere)
        return ap.align(node, robot.yaw_off, 'odom', hint if hint is not None else robot.ball, **kw)
    return go


def test_finishes_on_odometry_when_the_ball_goes_under_the_arm(run):
    # R3 run: lined up out to the side, then a +22.8 cm translate puts it under the arm
    r = Robot((0.415, -0.853), yaw_off=0.0)
    res = run(r)
    assert res.ok, res.reason
    assert any(s.get('hidden') for s in res.steps)
    assert abs(res.along) <= ap.ALONG_TOL and abs(res.side) <= ap.SIDE_TOL
    # the club head ends up at the ball (the blind move made)
    hx, hy = club.CLUB.head(res.extension)
    bx, by = r.base()
    assert (bx, by) == pytest.approx((hx, hy), abs=0.015)


def test_a_missing_ball_where_the_camera_sees_still_stops(run):
    r = Robot((0.415, -0.853), hidden_flag=False)          # gone, not behind the body
    r.elsewhere = lambda node, exclude: (None, [])
    res = run(r)
    assert not res.ok and 'isn\'t where it should be' in res.reason


def test_no_ball_ever_seen_is_not_assumed(run):
    r = Robot((0.2, -0.853))                                # hidden from the first look
    res = run(r)
    assert not res.ok and 'isn\'t where it should be' in res.reason


def test_hidden_by_body_in_the_sim_picture():
    import test_approach_fixes as t
    bd = pytest.importorskip('mini_golf.perception.ball_detector')
    n = t._view((1.2, -0.7), joints={'joint_lift': 1.05, 'wrist_extension': 0.2,
                                     'joint_wrist_yaw': 3.05}, aim=(0.25, -0.75, 0.0))
    rows = []
    for i in range(14):
        x = -0.1 + 0.05 * i
        rows.append(f'{x:+.2f} ' + ''.join('#' if bd.hidden_by_body(n, (x, -1.1 + 0.05 * k), 'base_link')
                                           else '.' for k in range(18)))
    print('\n'.join(rows))
    assert not bd.hidden_by_body(n, (1.2, -0.7), 'base_link')        # the ball in plain view
    assert any('#' in r for r in rows)


def test_a_ball_seen_away_from_where_it_should_be_is_trusted(run):
    # the hint 45 cm off (further than FIRST_LOOK_RADIUS): the camera sees it elsewhere
    r = Robot((0.6, -0.8))
    res = run(r, hint=(0.6, -0.35))
    assert res.ok, res.reason
    assert res.steps[0].get('seen_elsewhere')
    hx, hy = club.CLUB.head(res.extension)
    assert r.base() == pytest.approx((hx, hy), abs=0.015)


def test_several_ball_like_things_elsewhere_still_stop(run):
    r = Robot((0.6, -0.8), decoys=[(0.9, -0.2)])
    res = run(r, hint=(0.6, -0.35))
    assert not res.ok and '2 ball-like things elsewhere' in res.reason


def test_remeasure_trusts_the_camera_when_the_ball_is_elsewhere(monkeypatch):
    stroke = pytest.importorskip('mini_golf.game.stroke')
    bd = pytest.importorskip('mini_golf.perception.ball_detector')
    head = pytest.importorskip('mini_golf.perception.head')
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=print, warn=print, error=print),
                           switch_to_position_mode=lambda: None)
    monkeypatch.setattr(arm, 'is_tucked', lambda n: True)
    monkeypatch.setattr(head, 'look_at', lambda *a, **k: None)
    monkeypatch.setattr(bd, 'measure_ball', lambda *a, **k: None)
    monkeypatch.setattr(bd, 'ball_candidates', lambda *a, **k: [(1.55, -0.62, 5)])
    ball, why = stroke.remeasure_ball(node, 'odom', (1.40, -0.85), ())
    assert ball == pytest.approx((1.55, -0.62)) and why == ''
    monkeypatch.setattr(bd, 'ball_candidates', lambda *a, **k: [(1.55, -0.62, 5), (2.0, 0.3, 4)])
    ball, why = stroke.remeasure_ball(node, 'odom', (1.40, -0.85), ())
    assert ball is None and '2 ball-like things' in why
