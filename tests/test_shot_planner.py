"""Tests for choosing the shot (G3), on synthetic maps with an R2-like swing."""
import math
import os
import sys

import pytest

sp = pytest.importorskip('mini_golf.game.shot_planner')
fz = pytest.importorskip('mini_golf.game.feasibility')
sm = pytest.importorskip('mini_golf.game.shot_model')
sys.path.insert(0, os.path.dirname(__file__))
from test_feasibility import room  # noqa: E402

# R2's calibration (the new club): the table flattens at ~1.77 m above 2 rad/s
MODEL = sm.ShotModel(k=0.804, decel=0.17, direction_bias=math.radians(12.2),
                     direction_sd=math.radians(3.2), distance_sd=0.034, min_speed=0.6, max_speed=2.5,
                     shots=18, power=1.05,
                     table=[(0.6, 0.477), (0.8, 0.525), (1.0, 0.889), (1.5, 1.442), (2.0, 1.766), (2.5, 1.766)])
PIN_R = 0.043


def plan(grid, ball, pin, **kw):
    return sp.plan_shot(grid, ball, pin, model=MODEL, target_radius=PIN_R, **kw)


def off_direct(c, ball, pin):
    return abs(math.degrees(sp._wrap(c.direction - math.atan2(pin[1] - ball[1], pin[0] - ball[0]))))


def test_open_floor_in_range_goes_straight_at_the_pin():
    ball, pin = (1.5, -0.7), (2.5, 0.0)
    p = plan(room(), ball, pin)
    assert p.best is not None and p.reason == ''
    assert off_direct(p.best, ball, pin) < 3
    assert p.best.p_hit > 0.5
    assert MODEL.distance(p.best.speed) >= math.dist(ball, pin) - 0.1     # reaches the pin
    assert p.best.stance.ok
    assert p.seconds < 10


def test_far_pin_lays_up_towards_it():
    ball, pin = (0.0, 0.0), (4.0, 0.5)
    p = plan(room(), ball, pin)
    assert p.best.p_hit == 0
    rest = p.best.expected_rest
    assert math.dist(rest, pin) < math.dist(ball, pin) - 1.4             # most of the longest roll
    assert off_direct(p.best, ball, pin) < 15


def test_box_in_the_way_is_played_round():
    box = (1.8, -0.5, 2.2, 0.5)
    g = room(boxes=[box])
    ball, pin = (1.0, 0.0), (3.0, 0.0)
    p = plan(g, ball, pin)
    assert off_direct(p.best, ball, pin) > 10                            # not into the box
    field = fz.distance_field(sp._ball_grid(g, pin), pin, PIN_R)
    assert field.value(*p.best.expected_rest) < field.value(*ball) - 0.5   # closer by ball path
    inside = [r for r in p.best.rests if box[0] <= r[0] <= box[2] and box[1] <= r[1] <= box[3]]
    assert not inside


def test_ball_against_a_wall_is_stuck():
    p = plan(room(), (2.5, -3.0 + 0.021 + 0.05), (2.5, 1.0))
    assert p.best is None and 'stuck' in p.reason


def test_stuck_ball_is_played_anyway_when_forced():
    ball, pin = (2.5, -3.0 + 0.021 + 0.05), (2.5, 1.0)
    p = plan(room(), ball, pin, force=True)
    assert p.best is not None and not p.best.stance.ok and 'forced' in p.reason
    assert math.sin(p.best.direction) > 0                                # away from the wall


def test_ball_near_a_wall_plays_away_or_along_it():
    ball = (2.5, -3.0 + 0.40)                                            # 40 cm off the bottom wall
    p = plan(room(), ball, (2.5, 1.0))
    assert p.best is not None and p.best.stance.ok
    assert fz.free_run(sp._ball_grid(room(), (2.5, 1.0)), ball, p.best.direction) >= fz.MIN_FREE_RUN - 1e-9
    assert math.sin(p.best.direction) > 0                                # away from the wall (up)


def test_rest_of_the_chosen_shot_is_playable():
    ball, pin = (0.0, 0.0), (4.0, 0.5)
    p = plan(room(), ball, pin)
    assert fz.playable(room(), p.best.expected_rest, bias=MODEL.direction_bias).ok


def test_same_seed_same_plan():
    a = plan(room(), (1.5, -0.7), (2.5, 0.0))
    b = plan(room(), (1.5, -0.7), (2.5, 0.0))
    assert (a.best.direction, a.best.speed) == (b.best.direction, b.best.speed)


def test_top_candidates_are_distinct_and_sorted():
    p = plan(room(), (1.5, -0.7), (2.5, 0.0))
    scores = [c.score for c in p.top]
    assert scores == sorted(scores, reverse=True) and len(p.top) >= 2
    dirs = [c.direction for c in p.top]
    assert all(abs(sp._wrap(a - b)) > sp.KEEP_APART - 1e-9 for i, a in enumerate(dirs) for b in dirs[i + 1:])


# --- G4: re-aiming after the close look (R3: the far look was ~12 cm off) ---

def test_reaim_a_shot_at_the_pin_keeps_pointing_at_it():
    st = pytest.importorskip('mini_golf.game.stroke')
    far, close, pin = (1.54, -0.58), (1.45, -0.75), (2.5, 0.0)     # 17 cm further from the pin
    direct = math.atan2(pin[1] - far[1], pin[0] - far[0])
    d, sp_ = st.reaim(far, close, pin, direct + math.radians(1.0), 1.5, 0.7, MODEL)
    new_line = math.atan2(pin[1] - close[1], pin[0] - close[0])
    assert d == pytest.approx(new_line + math.radians(1.0))      # the same 1 deg offset, from the true ball
    longer = math.dist(close, pin) - math.dist(far, pin)
    assert MODEL.distance(sp_) == pytest.approx(MODEL.distance(1.5) + longer, abs=0.01)


def test_reaim_a_lay_up_aims_at_the_same_spot():
    st = pytest.importorskip('mini_golf.game.stroke')
    far, close, pin = (0.0, 0.0), (0.05, -0.1), (4.0, 0.5)
    d0 = math.radians(7.0)
    d, sp_ = st.reaim(far, close, pin, d0, 2.0, 0.0, MODEL)
    roll = MODEL.distance(2.0)
    aim = (roll * math.cos(d0), roll * math.sin(d0))
    land = (close[0] + MODEL.distance(sp_) * math.cos(d), close[1] + MODEL.distance(sp_) * math.sin(d))
    assert math.dist(land, aim) < 0.06


def test_reaim_with_no_shift_changes_nothing():
    st = pytest.importorskip('mini_golf.game.stroke')
    assert st.reaim((1.0, 0.0), (1.0, 0.0), (2.0, 0.0), 0.1, 1.2, 0.8, MODEL) == pytest.approx((0.1, 1.2))
    assert st.reaim((1.0, 0.0), (1.0, 0.0), (4.0, 0.0), 0.1, 2.0, 0.0, MODEL) == pytest.approx((0.1, 2.0))


def test_close_to_the_pin_goes_straight_at_it():
    # R5 (2026-12-08): the ball stopped ~0.35 m short of the pin; the pin (a lidar
    # obstacle) was in the follow-through's sweep for every shot at it, so the planner
    # nudged the ball sideways. The pin is left out of the swing-arc check now.
    for d in (0.3, 0.4, 0.5):
        pin = (3.0, 0.0)
        ball = (pin[0] - d, 0.0)
        p = plan(room(boxes=[(pin[0] - 0.03, -0.03, pin[0] + 0.03, 0.03)]), ball, pin)
        assert p.best is not None and p.reason == ''
        assert off_direct(p.best, ball, pin) < 6, d
        assert p.best.p_hit > 0.5, d
