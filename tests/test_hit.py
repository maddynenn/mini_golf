"""Tests for the hit judgement (P5), on synthetic tracks."""
import math
import random
from types import SimpleNamespace

import pytest

hit = pytest.importorskip('mini_golf.game.hit')
tracker = pytest.importorskip('mini_golf.perception.tracker')

SHAPE = SimpleNamespace(diameter_at_ball_height=0.086)
PIN = (2.0, 0.0)
TOUCH = hit.hit_distance(SHAPE)          # ~7.4 cm


def line(a, b, n, t0=0.0, dt=1 / 15):
    return [(t0 + k * dt, a[0] + (b[0] - a[0]) * k / (n - 1), a[1] + (b[1] - a[1]) * k / (n - 1))
            for k in range(n)]


def track(points, status='stopped', velocity=(0.0, 0.0)):
    last = points[-1][1:] if points else (0.0, 0.0)
    rest = last if status == 'stopped' else (last[0] + velocity[0], last[1] + velocity[1])
    return tracker.Track(status, points, last, velocity, rest, points[-1][0] if points else 0.0)


def test_touching_distance_from_the_measured_pin():
    assert TOUCH == pytest.approx(0.043 + 0.021335 + 0.01)


def test_straight_into_the_pin_and_back_is_a_hit():
    pts = line((1.0, 0.0), (1.94, 0.0), 15) + line((1.93, 0.0), (1.8, 0.0), 10, t0=1.0)
    j = hit.judge(track(pts), PIN, SHAPE)
    assert j.result == 'hit' and j.closest < TOUCH


def test_passing_5_cm_beyond_touching_is_a_miss():
    y = TOUCH + 0.05
    j = hit.judge(track(line((1.0, y), (2.6, y), 25)), PIN, SHAPE)
    assert j.result == 'miss' and j.closest == pytest.approx(y, abs=0.005)


def test_one_wild_point_next_to_the_pin_is_not_a_hit():
    """R1's tracks jump 10-40 cm: a single point that lands on the pin mustn't count."""
    y = 0.15
    pts = line((1.0, y), (2.6, y), 25)
    i = min(range(len(pts)), key=lambda k: abs(pts[k][1] - PIN[0]))
    pts[i] = (pts[i][0], PIN[0], 0.0)                    # jumps onto the pin
    assert hit.judge(track(pts), PIN, SHAPE).result == 'miss'


def test_a_sharp_turn_next_to_the_pin_is_a_hit():
    # glances off: heading +x, turns 50 degrees 9 cm from the pin's axis
    p = (PIN[0] - 0.06, 0.065)
    a = math.radians(50)
    pts = line((1.0, 0.065), p, 15) + line(p, (p[0] + 0.5 * math.cos(a), p[1] + 0.5 * math.sin(a)), 10, t0=1.0)
    j = hit.judge(track(pts), PIN, SHAPE)
    assert j.closest > TOUCH and j.result == 'hit' and 'turned' in j.reason


def test_a_gentle_curve_far_from_the_pin_is_not_a_bounce():
    pts = line((1.0, 0.3), (1.8, 0.3), 12) + line((1.8, 0.3), (2.5, 0.55), 10, t0=1.0)
    assert hit.judge(track(pts), PIN, SHAPE).result == 'miss'


def test_lost_at_the_pin_heading_into_it_and_not_found_is_a_hit():
    pts = line((1.0, 0.0), (1.9, 0.0), 14)
    t = track(pts, 'lost', velocity=(0.6, 0.0))
    assert hit.judge(t, PIN, SHAPE).result == 'hit'
    # ...but found afterwards well away: a miss
    assert hit.judge(t, PIN, SHAPE, found_after=(2.5, 0.4)).result == 'miss'


def test_lost_near_the_pin_heading_away_is_unsure():
    pts = line((2.3, 0.3), (2.1, 0.1), 6)[::-1]           # moving away from the pin
    t = track(pts, 'lost', velocity=(0.5, 0.5))
    assert hit.judge(t, PIN, SHAPE).result == 'unsure'


def test_lost_far_away_and_not_found_is_unsure():
    t = track(line((1.0, 0.5), (1.5, 0.8), 8), 'lost', velocity=(0.5, 0.3))
    assert hit.judge(t, PIN, SHAPE).result == 'unsure'


def test_at_rest_touching_is_a_hit_and_close_is_unsure():
    near = (PIN[0] - TOUCH + 0.005, 0.0)
    assert hit.judge(track(line((1.0, 0.0), (1.5, 0.0), 8), 'lost'), PIN, SHAPE,
                     found_after=near).result == 'hit'
    close = (PIN[0], TOUCH + 0.05)
    assert hit.judge(track(line((1.0, 0.3), (1.5, 0.3), 8), 'lost'), PIN, SHAPE,
                     found_after=close).result == 'unsure'


def test_jumpy_r1_like_track_into_the_pin_is_a_hit_and_past_it_a_miss():
    rng = random.Random(2)

    def jumpy(pts):
        return [(t, x + rng.gauss(0, 0.02), y + (rng.choice((-1, 1)) * 0.25 if k % 5 == 2 else rng.gauss(0, 0.02)))
                for k, (t, x, y) in enumerate(pts)]
    # into the pin, bouncing back 11 cm (the sim's bounced back 17 cm)
    into = jumpy(line((1.0, 0.0), (1.94, 0.0), 20) + line((1.93, 0.0), (1.83, 0.0), 6, t0=1.4)) \
        + [(2.0, 1.83, 0.0)] * 6
    assert hit.judge(track(into), PIN, SHAPE).result == 'hit'
    past = jumpy(line((1.0, 0.2), (2.8, 0.2), 30)) + [(2.2, 2.8, 0.2)] * 6
    assert hit.judge(track(past), PIN, SHAPE).result == 'miss'


def test_never_seen_moving_is_unsure():
    assert hit.judge(track([], 'timeout'), PIN, SHAPE).result == 'unsure'


def test_check_hit_asks_the_person_when_unsure(monkeypatch):
    from mini_golf.game import help
    asked = []
    monkeypatch.setattr(help, 'prompt', lambda node, msg, choices=None: asked.append(msg) or 'y')
    monkeypatch.setattr(hit, 'look_after', lambda *a, **k: None)
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=lambda m: None))
    t = track(line((1.0, 0.5), (1.5, 0.8), 8), 'lost', velocity=(0.5, 0.3))
    j = hit.check_hit(node, t, PIN, SHAPE, 'odom')
    assert asked and j.result == 'hit' and j.reason.startswith('the person said y')
    j = hit.check_hit(node, t, PIN, SHAPE, 'odom', ask=False)
    assert j.result == 'unsure'


def test_stopping_just_short_of_the_pin_with_no_clear_contact_is_unsure():
    """It may have just touched it: ask rather than guess (a false hit ends the game)."""
    pts = line((1.0, 0.0), (1.89, 0.0), 15) + [(1.0, 1.89, 0.0)] * 6
    assert hit.judge(track(pts), PIN, SHAPE).result == 'unsure'


def test_r4_false_hit_a_jump_from_beside_the_pin_to_tape_is_not_a_hit():
    """R4's second hit check, roll 1: 4 points, the first 6 cm from the pin, then
    a jump to tape 0.9 m away in 0.27 s. It didn't touch: not a HIT."""
    pin = (2.016, 0.117)
    pts = [(0.0, 1.96, 0.17), (0.27, 1.08, 0.08), (0.73, 0.95, -0.52), (1.87, 0.95, -1.17)]
    j = hit.judge(track(pts, status='lost', velocity=(0.0, -0.5)), pin, SHAPE)
    assert j.result != 'hit', j


def test_smoothing_reaches_the_ends_of_the_track():
    pts = [(0.0, 5.0, 5.0), (0.1, 1.0, 0.0), (0.2, 1.1, 0.0), (0.3, 1.2, 0.0), (0.4, 9.0, 9.0)]
    path = hit.smooth(pts)
    assert path[0] == (1.1, 0.0) and path[-1] == (1.2, 0.0)


def test_a_jump_faster_than_a_ball_is_not_a_path_through_the_pin():
    # two clean ends either side of the pin, 2 m apart in 0.1 s: a jump between two things
    pts = line((1.0, 0.0), (1.1, 0.0), 3) + line((3.0, 0.0), (3.1, 0.0), 3, t0=0.2)
    assert hit.closest_approach([p[1:] for p in pts], PIN, [p[0] for p in pts]) > 0.5
    assert hit.judge(track(pts), PIN, SHAPE).result != 'hit'


def test_one_or_two_points_by_the_pin_are_not_enough_for_a_path_hit():
    pts = [(0.0, 1.97, 0.0), (0.07, 1.98, 0.01)]
    assert hit.judge(track(pts, status='lost', velocity=(0.0, 0.0)), PIN, SHAPE).result != 'hit' or \
        'path' not in hit.judge(track(pts, status='lost'), PIN, SHAPE).reason


def test_a_track_ending_on_a_pin_sliver_is_not_a_hit():
    """Something ball-like by the pin's base, seen before the shot: the tracker
    'stops' there after the ball has gone past. Not a hit: unsure at most."""
    sliver = (1.97, -0.06)
    pts = line((1.0, -0.3), (1.6, -0.25), 8) + [(0.6 + k * 0.3, sliver[0], sliver[1]) for k in range(5)]
    t = tracker.Track('stopped', pts, sliver, (0.0, 0.0), sliver, 2.0)
    assert hit.judge(t, PIN, SHAPE).result == 'hit'                       # what happened without it
    j = hit.judge(t, PIN, SHAPE, slivers=[sliver])
    assert j.result != 'hit', j
    assert hit.judge(t, PIN, SHAPE, found_after=sliver, slivers=[sliver]).result != 'hit'
