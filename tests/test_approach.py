"""Tests for the precise approach (N4) and the pre-swing check (N5)."""
import math
import random
from types import SimpleNamespace

import pytest

ap = pytest.importorskip('mini_golf.navigation.approach')
ps = pytest.importorskip('mini_golf.game.preswing')
club = pytest.importorskip('mini_golf.manipulation.club')

MODEL = club.ClubModel([(0.05, -0.009, -0.5823), (0.15, -0.0091, -0.6893), (0.2, -0.0062, -0.7472),
                        (0.3, -0.0057, -0.8459), (0.45, -0.0138, -0.9866)])
AHEAD = ap.PRE_IMPACT_AHEAD


def ball_where_it_should_be(e=0.2):
    hx, hy = MODEL.head(e)
    return (hx + AHEAD, hy)


def test_heading_first_and_clamped():
    c = ap.plan_correction(ball_where_it_should_be(), math.radians(50), 0.2, MODEL)
    assert c.kind == 'rotate' and c.value == pytest.approx(ap.MAX_ROTATE)
    c = ap.plan_correction(ball_where_it_should_be(), math.radians(-2), 0.2, MODEL)
    assert c.kind == 'rotate' and c.value == pytest.approx(math.radians(-2))


def test_out_to_the_side_sets_the_extension():
    bx, by = ball_where_it_should_be()
    c = ap.plan_correction((bx, by - 0.08), 0.0, 0.2, MODEL)
    assert c.kind == 'extend'
    assert MODEL.head(c.value)[1] == pytest.approx(by - 0.08, abs=1e-6)


def test_out_of_the_arms_reach_sidesteps():
    bx, _ = ball_where_it_should_be()
    far = (bx, -1.2)                                         # needs > 0.45 m extension
    c = ap.plan_correction(far, 0.0, 0.2, MODEL)
    assert c.kind == 'sidestep' and c.value < 0               # move right, towards it
    mid = sum(ap.SWING_EXTENSION_RANGE) / 2
    assert far[1] - c.value == pytest.approx(MODEL.head(mid)[1])
    near = (bx, -0.55)                                       # needs < 0.10 m
    c = ap.plan_correction(near, 0.0, 0.2, MODEL)
    assert c.kind == 'sidestep' and c.value > 0               # move left, away from it


def test_along_the_heading_translates():
    bx, by = ball_where_it_should_be()
    c = ap.plan_correction((bx + 0.12, by), 0.0, 0.2, MODEL)
    assert c.kind == 'translate' and c.value == pytest.approx(0.12)
    c = ap.plan_correction((bx - 0.5, by), 0.0, 0.2, MODEL)
    assert c.kind == 'translate' and c.value == pytest.approx(-ap.MAX_TRANSLATE)


def test_done_within_tolerance_and_fail_when_too_close():
    bx, by = ball_where_it_should_be()
    assert ap.plan_correction((bx + 0.005, by - 0.005), math.radians(0.3), 0.2, MODEL).kind == 'done'
    assert ap.plan_correction((0.2, -0.3), 0.0, 0.2, MODEL).kind == 'fail'


def simulate(ball_world, robot, shot_yaw, rng, ext=0.2, noise=0.005, move_noise=0.02):
    """Run plan_correction on a simulated robot: exact geometry, noisy
    measurements, moves off by up to move_noise (relative). Returns the final
    robot pose, extension, the number of moves, and the closest the base came."""
    x, y, a = robot
    closest = math.inf
    for i in range(1, ap.MAX_ITERATIONS + 1):
        dx, dy = ball_world[0] - x, ball_world[1] - y
        closest = min(closest, math.hypot(dx, dy))
        bb = (math.cos(a) * dx + math.sin(a) * dy + rng.gauss(0, noise),
              -math.sin(a) * dx + math.cos(a) * dy + rng.gauss(0, noise))
        c = ap.plan_correction(bb, ap.wrap(shot_yaw - a), ext, MODEL)
        k = 1 + rng.uniform(-move_noise, move_noise)
        if c.kind == 'done':
            x, y = x + AHEAD * math.cos(a), y + AHEAD * math.sin(a)       # the blind move
            return (x, y, a), ext, i, closest
        if c.kind == 'fail':
            raise AssertionError(c.reason)
        if c.kind == 'rotate':
            a += c.value * k
        elif c.kind == 'translate':
            x, y = x + c.value * k * math.cos(a), y + c.value * k * math.sin(a)
        elif c.kind == 'extend':
            ext = c.value
        elif c.kind == 'sidestep':
            x, y = x - c.value * k * math.sin(a), y + c.value * k * math.cos(a)
    raise AssertionError('did not converge')


def test_converges_from_nav2_like_errors_and_never_nears_the_ball():
    rng = random.Random(3)
    for _ in range(40):
        shot_yaw = rng.uniform(-math.pi, math.pi)
        ball = (rng.uniform(-2, 2), rng.uniform(-2, 2))
        hx, hy = MODEL.head(0.2)
        c, s = math.cos(shot_yaw), math.sin(shot_yaw)
        # the pre-impact pose, then off by up to 20 cm and 15 degrees (Nav2: 15 cm, 14 deg)
        px = ball[0] - (c * (hx + AHEAD) - s * hy)
        py = ball[1] - (s * (hx + AHEAD) + c * hy)
        start = (px + rng.uniform(-0.2, 0.2), py + rng.uniform(-0.2, 0.2),
                 shot_yaw + math.radians(rng.uniform(-15, 15)))
        (x, y, a), ext, moves, closest = simulate(ball, start, shot_yaw, rng)
        head = MODEL.head(ext)
        head_world = (x + math.cos(a) * head[0] - math.sin(a) * head[1],
                      y + math.sin(a) * head[0] + math.cos(a) * head[1])
        assert math.dist(head_world, ball) < 0.02, (moves, head_world, ball)
        assert abs(ap.wrap(a - shot_yaw)) < math.radians(0.6)
        assert closest > ap.MIN_BASE_TO_BALL
        assert ap.SWING_EXTENSION_RANGE[0] - 1e-9 <= ext <= ap.SWING_EXTENSION_RANGE[1] + 1e-9


# --- N5: the pre-swing check ---

def lined_up(**kw):
    r = dict(ok=True, reason='lined up', ball=ball_where_it_should_be(), extension=0.2,
             yaw_error=0.0, along=0.004, side=-0.003, iterations=4, blind_commanded=AHEAD,
             blind_moved=AHEAD + 0.003)
    r.update(kw)
    return ap.AlignResult(**r)


BACK, FOLLOW = -1.57, 1.0


def test_check_passes_when_all_is_well():
    assert ps.check(lined_up(), MODEL, [], BACK, FOLLOW) == []
    far = [(3.0, 0.0), (0.0, 2.0), (-2.0, -2.0)]
    assert ps.check(lined_up(), MODEL, far, BACK, FOLLOW) == []


def test_check_refuses_a_ball_off_or_a_bad_blind_move_or_no_scan():
    assert 'cm off' in ps.check(lined_up(along=0.03), MODEL, [], BACK, FOLLOW)[0]
    assert 'blind move' in ps.check(lined_up(blind_moved=AHEAD - 0.02), MODEL, [], BACK, FOLLOW)[0]
    assert 'no lidar' in ps.check(lined_up(), MODEL, None, BACK, FOLLOW)[0]
    assert 'not lined up' in ps.check(lined_up(ok=False, reason='ball not seen'), MODEL, [], BACK, FOLLOW)[0]


def test_check_refuses_something_in_the_swing_arc():
    wrist, reach = ps.club_geometry(0.2, MODEL)
    # a box where the club passes on the follow-through (yaw 0.6)
    inside = (wrist[0] + reach * math.sin(0.6), wrist[1] - reach * math.cos(0.6))
    problems = ps.check(lined_up(), MODEL, [inside], BACK, FOLLOW)
    assert problems and 'swing arc' in problems[0]
    # beyond the reach, or round past the follow-through: fine
    beyond = (wrist[0] + (reach + 0.3) * math.sin(0.6), wrist[1] - (reach + 0.3) * math.cos(0.6))
    past = (wrist[0] + reach * math.sin(2.2), wrist[1] - reach * math.cos(2.2))
    assert ps.check(lined_up(), MODEL, [beyond, past], BACK, FOLLOW) == []


def test_the_lowered_club_itself_is_ignored():
    wrist, reach = ps.club_geometry(0.2, MODEL)
    club_pt = (wrist[0] + 0.6 * reach * math.sin(BACK), wrist[1] - 0.6 * reach * math.cos(BACK))
    assert ps.check(lined_up(), MODEL, [club_pt], BACK, FOLLOW, club_yaw=BACK) == []
    assert ps.check(lined_up(), MODEL, [club_pt], BACK, FOLLOW, club_yaw=None) != []


def test_make_check_logs_and_returns(monkeypatch):
    from mini_golf.perception import target_detector
    monkeypatch.setattr(target_detector, 'lidar_points', lambda node, frame: ([], (0, 0), 0.01))
    logged = []
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=logged.append, warn=logged.append),
                           joint_state=None)
    assert ps.make_check(node, lined_up(), MODEL)() is True
    assert ps.make_check(node, lined_up(along=0.05), MODEL)() is False
    assert any('pre-swing check' in m for m in logged)


def test_the_lowered_club_is_ignored_near_the_wrist_r3():
    # R3 (2026-12-07): extension 0.334, the wrist stopped at -1.2834 rad; returns on the
    # club 16 cm from the wrist, ~10 deg off the yaw (3 cm: the shaft's width) called it off
    ext, yaw = 0.334, -1.2834
    wrist, reach = ps.club_geometry(ext, MODEL)
    on_club = []
    for r, side in ((0.16, 0.03), (0.16, -0.03), (0.25, 0.035), (0.37, 0.03), (0.45, -0.02)):
        a = yaw + math.atan2(side, r)
        on_club.append((wrist[0] + math.hypot(r, side) * math.sin(a),
                        wrist[1] - math.hypot(r, side) * math.cos(a)))
    assert ps.check(lined_up(extension=ext), MODEL, on_club, BACK, FOLLOW, club_yaw=yaw) == []
    # something in the downswing's way, 12 deg ahead of the club at the head: still refused
    a = yaw + math.radians(12)
    box = (wrist[0] + reach * math.sin(a), wrist[1] - reach * math.cos(a))
    problems = ps.check(lined_up(extension=ext), MODEL, [box], BACK, FOLLOW, club_yaw=yaw)
    assert problems and 'swing arc' in problems[0] and 'from the club' in problems[0]


def test_the_shaft_behind_the_club_line_is_not_in_the_way_r3():
    # R3 (2026-12-07 15:35): the lowered-club scan's returns near the wrist (the shaft,
    # ~4.5 cm to the side of the club's line, away from the downswing), as logged
    ext, yaw = 0.363, -1.2847
    shaft = [(-0.201, -0.514), (-0.198, -0.516), (-0.195, -0.517), (-0.192, -0.518),
             (-0.189, -0.519), (-0.186, -0.520)]
    assert ps.check(lined_up(extension=ext), MODEL, shaft, BACK, FOLLOW, club_yaw=yaw) == []
    # without the club's angle the old, wider area still counts them (conservative)
    assert ps.check(lined_up(extension=ext), MODEL, shaft, BACK, FOLLOW) != []
    wrist, reach = ps.club_geometry(ext, MODEL)
    # just ahead of the club (on the downswing's side, 8 cm off its line at the head): refused
    a = yaw + math.atan2(0.08, reach)
    ahead = (wrist[0] + reach * math.sin(a), wrist[1] - reach * math.cos(a))
    assert ps.check(lined_up(extension=ext), MODEL, [ahead], BACK, FOLLOW, club_yaw=yaw) != []
    # at the follow-through end, the margin still applies
    a = FOLLOW + math.radians(10)
    past = (wrist[0] + reach * math.sin(a), wrist[1] - reach * math.cos(a))
    assert ps.check(lined_up(extension=ext), MODEL, [past], BACK, FOLLOW, club_yaw=yaw) != []


def test_only_something_in_the_swing_arc_is_re_planned():
    stroke = pytest.importorskip('mini_golf.game.stroke')
    assert stroke.arc_blocked(['3 lidar returns in the swing arc (nearest at (0.35, -0.70) in base_link)'])
    assert not stroke.arc_blocked([])
    assert not stroke.arc_blocked(['the ball was 3.0 cm off at the last look'])
    assert not stroke.arc_blocked(['the ball was 3.0 cm off at the last look', '1 lidar returns in the swing arc'])
