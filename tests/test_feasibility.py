"""Tests for stance, playability and the distance-to-pin field (G2)."""
import math
import time

import pytest

fz = pytest.importorskip('mini_golf.game.feasibility')
ob = pytest.importorskip('mini_golf.world.obstacles')
shot = pytest.importorskip('mini_golf.game.shot')

BIAS = math.radians(28)


def room(x0=-1.0, x1=6.0, y0=-3.0, y1=3.0, boxes=(), res=0.05):
    g = ob.ObstacleGrid.empty(((x0 + x1) / 2, (y0 + y1) / 2), size=max(x1 - x0, y1 - y0) + 0.6,
                              resolution=res)
    for r in range(g.height):
        for c in range(g.width):
            x, y = g.to_world(c, r)
            outside = not (x0 < x < x1 and y0 < y < y1)
            in_box = any(bx0 <= x <= bx1 and by0 <= y <= by1 for bx0, by0, bx1, by1 in boxes)
            g.static[r, c] = outside or in_box
    return g


def test_open_floor_stance_and_playable():
    g = room()
    s = fz.stance(g, (2.5, 0.0), 0.0, bias=BIAS)
    assert s.ok and not s.problems
    assert s.pose[2] == pytest.approx(-BIAS)
    p = fz.playable(g, (2.5, 0.0), bias=BIAS)
    assert p.ok and len(p.directions) == fz.N_DIRECTIONS


def test_a_box_in_the_swing_arc_or_at_the_staging_pose():
    ball = (2.5, 0.0)
    pose = shot.shot_pose_for(ball, 0.0, fz._club(0.2, None)[2], BIAS)
    # a small box where the club head passes on the follow-through (wrist yaw 0.6):
    # the head moves on a circle round the wrist
    c, s = math.cos(pose[2]), math.sin(pose[2])
    wrist, reach, _ = fz._club(0.2, None)
    hx, hy = wrist[0] + reach * math.sin(0.6), wrist[1] - reach * math.cos(0.6)
    bx, by = pose[0] + c * hx - s * hy, pose[1] + s * hx + c * hy
    g = room(boxes=[(bx - 0.04, by - 0.04, bx + 0.04, by + 0.04)])
    st = fz.stance(g, ball, 0.0, bias=BIAS)
    assert not st.ok and any('swing arc' in p for p in st.problems)
    staging = shot.staging_pose(pose)
    g = room(boxes=[(staging[0] - 0.05, staging[1] - 0.05, staging[0] + 0.05, staging[1] + 0.05)])
    st = fz.stance(g, ball, 0.0, bias=BIAS)
    assert not st.ok and any('staging pose' in p for p in st.problems)


def test_ball_3_cm_from_a_wall_cant_be_hit_away_from_it():
    """The club head's toe would hit the wall on any shot angled away from it."""
    g = room()
    ball = (2.5, -3.0 + fz.BALL_RADIUS + 0.03)          # 3 cm off the bottom wall (y = -3)
    p = fz.playable(g, ball, bias=BIAS)
    away = math.pi / 2                                  # straight away from the wall
    near_away = [d for d in p.directions if abs(math.atan2(math.sin(d - away), math.cos(d - away)))
                 < math.radians(60)]
    assert not near_away
    assert len(p.directions) < fz.N_DIRECTIONS / 3


def test_corner_pocket_is_not_playable():
    g = room()
    ball = (6.0 - fz.BALL_RADIUS - 0.04, 3.0 - fz.BALL_RADIUS - 0.04)
    p = fz.playable(g, ball, bias=BIAS)
    assert not p.ok and p.why.startswith('no direction')


def test_ball_inside_an_obstacle():
    g = room(boxes=[(2.0, -0.5, 3.0, 0.5)])
    assert fz.playable(g, (2.5, 0.0)).why == 'the ball is in an obstacle'


def test_distance_field_goes_round_a_wall():
    # a wall from the bottom up to y = 1 at x = 2.5; the pin beyond it
    g = room(boxes=[(2.45, -3.0, 2.55, 1.0)])
    pin = (4.0, -1.0)
    f = fz.distance_field(g, pin)
    assert f.value(*pin) == pytest.approx(0.0, abs=0.1)
    ball = (1.0, -1.0)
    straight = math.dist(ball, pin)
    assert f.value(*ball) > straight + 1.0              # round the end of the wall at y = 1
    # roughly the path over the wall's end: ball -> (2.5, ~1.05) -> pin
    via = (2.5, 1.0 + fz.BALL_RADIUS + 0.05)
    assert f.value(*ball) == pytest.approx(math.dist(ball, via) + math.dist(via, pin) - 0.064, abs=0.25)
    # beside the pin on its own side: about the straight distance
    assert f.value(4.0, 0.0) == pytest.approx(1.0 - 0.064, abs=0.1)


def test_distance_field_unreachable_is_inf():
    pen = [(3.4, -0.6, 4.6, -0.5), (3.4, 0.5, 4.6, 0.6), (3.4, -0.6, 3.5, 0.6), (4.5, -0.6, 4.6, 0.6)]
    g = room(boxes=pen)
    f = fz.distance_field(g, (4.0, 0.0))
    assert math.isinf(f.value(1.0, 0.0))
    assert f.value(4.2, 0.0) < 0.3


def test_fast_enough_for_planning():
    g = room(boxes=[(2.45, -3.0, 2.55, 1.0)])
    t = time.perf_counter()
    fz.playable(g, (1.0, -1.0), bias=BIAS)
    t1 = time.perf_counter()
    big = ob.ObstacleGrid.empty((0.0, 0.0), size=20.0)            # the test room's 20 x 20 m
    fz.distance_field(big, (3.0, 0.0))
    t2 = time.perf_counter()
    assert t1 - t < 2.0 and t2 - t1 < 3.0, (t1 - t, t2 - t1)


def test_a_stance_the_planner_accepts_passes_the_pre_swing_check():
    # R4 (2026-12-07): the planner's swing area was smaller than the pre-swing check's
    # (no margin past the follow-through or beyond the reach), so a shot whose
    # follow-through passed a box's corner was planned and then called off at the swing.
    # Now: anywhere a small box is put round the swing, if the stance is ok, the check
    # (with the club at the backswing, wrist stopped at -1.29) finds nothing in the arc.
    from mini_golf.game import preswing
    from mini_golf.manipulation import club, swing
    ball, direction = (2.5, 0.0), 0.0
    rejected = 0
    for ext in (0.2, 0.29, 0.36):       # planned at 0.2; N4 picks what puts the head on the ball
        # where the robot really stands for the swing: the club head on the ball at ext
        pose = shot.shot_pose_for(ball, direction, fz._club(ext, None)[2], BIAS)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wrist, reach = preswing.club_geometry(ext, club.CLUB)
        for a_deg in range(-90, 100, 6):
            for r in (0.2, 0.35, 0.5, 0.6, 0.7):
                a = math.radians(a_deg)
                bx, by = wrist[0] + r * math.sin(a), wrist[1] - r * math.cos(a)
                x, y = pose[0] + c * bx - s * by, pose[1] + s * bx + c * by
                g = room(boxes=[(x - 0.03, y - 0.03, x + 0.03, y + 0.03)])
                if math.hypot(x - ball[0], y - ball[1]) < 0.1:
                    continue                                  # a box on the ball
                st = fz.stance(g, ball, direction, bias=BIAS)
                # the box's cells as lidar returns, in base_link at the stance
                occ = [g.to_world(cc, rr) for rr in range(g.height) for cc in range(g.width)
                       if g.static[rr, cc] and abs(g.to_world(cc, rr)[0] - x) < 0.1
                       and abs(g.to_world(cc, rr)[1] - y) < 0.1]
                pts = [(c * (px - pose[0]) + s * (py - pose[1]),
                        -s * (px - pose[0]) + c * (py - pose[1])) for px, py in occ]
                bad = preswing.arc_intrusions(pts, wrist, reach, swing.BACKSWING_YAW,
                                              swing.IMPACT_YAW, club_yaw=-1.29)
                if st.ok:
                    assert not bad, (ext, a_deg, r, bad[:2])
                else:
                    rejected += 1
    assert rejected > 0


def test_the_pin_is_left_out_of_the_swing_arc_only():
    # R5 (2026-12-08): a pin 0.35 m ahead of the ball is in the follow-through's sweep;
    # without_pin lets the club sweep over it (planner and pre-swing check alike),
    # but the base still can't stand on it.
    from mini_golf.game import preswing
    from mini_golf.manipulation import club, swing
    ball, pin = (2.65, 0.0), (3.0, 0.0)
    g = room(boxes=[(pin[0] - 0.03, -0.03, pin[0] + 0.03, 0.03)])
    st = fz.stance(g, ball, 0.0, bias=BIAS)
    assert not st.ok and any('swing arc' in p for p in st.problems)
    st = fz.stance(g, ball, 0.0, bias=BIAS, arc_grid=fz.without_pin(g, pin))
    assert st.ok, st.problems
    # a stance on the pin itself is still refused
    on_pin = fz.stance(g, (pin[0] + 0.1, pin[1] - 0.7), 0.0, bias=BIAS, arc_grid=fz.without_pin(g, pin))
    assert any('room for the base' in p for p in on_pin.problems)
    # the pre-swing check: returns on the pin's face are left out, others still count
    face = [preswing.to_base(st.pose, (pin[0] - 0.05, pin[1] + 0.01 * k)) for k in range(-5, 6)]
    other = [preswing.to_base(st.pose, (ball[0] + 0.25, ball[1] + 0.15))]
    r = type('R', (), dict(ok=True, reason='', along=0, side=0, blind_commanded=None,
                           blind_moved=None, extension=0.2))()
    args = (r, club.CLUB)
    yaws = (swing.BACKSWING_YAW, swing.IMPACT_YAW)
    pin_base = preswing.to_base(st.pose, pin)
    assert preswing.check(*args, face, *yaws, club_yaw=-1.29)
    assert preswing.check(*args, face, *yaws, club_yaw=-1.29, pin_base=pin_base) == []
    assert preswing.check(*args, face + other, *yaws, club_yaw=-1.29, pin_base=pin_base)
