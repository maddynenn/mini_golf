"""Tests for the swing calibration model (M4)."""
import math
import sys
import os

import numpy as np
import pytest

sm = pytest.importorskip('mini_golf.game.shot_model')

TRUE = dict(k=0.6, decel=0.35, bias=math.radians(2.0), dir_sd=math.radians(1.5), dist_sd=0.08)


def simulated_shots(n_per_speed=6, speeds=(1.0, 1.5, 2.0, 2.5), seed=3, track=True):
    rng = np.random.default_rng(seed)
    shots = []
    for s in speeds:
        for _ in range(n_per_speed):
            heading = rng.uniform(-math.pi, math.pi)
            start = tuple(rng.uniform(-2, 2, 2))
            d = TRUE['k'] * s * s * (1 + rng.normal(0, TRUE['dist_sd']))
            a = heading + TRUE['bias'] + rng.normal(0, TRUE['dir_sd'])
            rest = (start[0] + d * math.cos(a), start[1] + d * math.sin(a))
            pts = []
            if track:
                v0 = math.sqrt(2 * TRUE['decel'] * d)
                t_stop = v0 / TRUE['decel']
                for t in np.arange(0.5, t_stop + 1.0, 1 / 15):
                    tt = min(t, t_stop)
                    r = v0 * tt - TRUE['decel'] * tt * tt / 2
                    pts.append((t, start[0] + r * math.cos(a) + rng.normal(0, 0.005),
                                start[1] + r * math.sin(a) + rng.normal(0, 0.005)))
            shots.append(sm.Shot(s, start, heading, rest, pts))
    return shots


def test_fit_recovers_the_model():
    m = sm.fit(simulated_shots())
    assert m.k == pytest.approx(TRUE['k'], rel=0.05)
    assert m.decel == pytest.approx(TRUE['decel'], rel=0.1)
    assert m.direction_bias == pytest.approx(TRUE['bias'], abs=math.radians(0.7))
    assert m.direction_sd == pytest.approx(TRUE['dir_sd'], rel=0.4)
    assert m.distance_sd == pytest.approx(TRUE['dist_sd'], rel=0.4)
    assert (m.min_speed, m.max_speed, m.shots) == (1.0, 2.5, 24)


def test_fit_without_tracks_keeps_the_default_deceleration():
    m = sm.fit(simulated_shots(track=False))
    assert m.decel == sm.DEFAULTS['decel'] and m.k == pytest.approx(TRUE['k'], rel=0.05)


def test_fit_ignores_shots_where_the_ball_did_not_move():
    shots = simulated_shots(n_per_speed=2) + [sm.Shot(2.0, (0, 0), 0.0, (0.01, 0.0), [])]
    assert sm.fit(shots).shots == 8
    with pytest.raises(ValueError):
        sm.fit([sm.Shot(2.0, (0, 0), 0.0, (0.0, 0.0), [])])


def test_speed_for_distance_is_the_inverse_and_clamped():
    m = sm.ShotModel(k=0.5, decel=0.4, direction_bias=0, direction_sd=0.02, distance_sd=0.1,
                     min_speed=0.5, max_speed=3.0)
    assert m.speed_for_distance(m.distance(2.0)) == pytest.approx(2.0)
    assert m.speed_for_distance(100.0) == 3.0 and m.speed_for_distance(0.0) == 0.5
    assert m.max_distance == pytest.approx(4.5)
    assert m.launch_speed(2.0) == pytest.approx(math.sqrt(2 * 0.4 * 2.0))


def test_sample_has_the_scatter():
    m = sm.ShotModel(k=0.5, decel=0.4, direction_bias=0.05, direction_sd=0.02, distance_sd=0.1,
                     min_speed=0.5, max_speed=3.0)
    rng = np.random.default_rng(0)
    d, a = np.array([m.sample(2.0, rng) for _ in range(4000)]).T
    assert d.mean() == pytest.approx(2.0, rel=0.02) and d.std() == pytest.approx(0.2, rel=0.1)
    assert a.mean() == pytest.approx(0.05, abs=0.002) and a.std() == pytest.approx(0.02, rel=0.1)


def test_roll_deceleration_from_a_track():
    a, v0 = 0.5, 1.2
    track = [(t, v0 * t - a * t * t / 2, 0.0) for t in np.arange(0.0, v0 / a, 0.1)]
    track += [(v0 / a + 0.1 * k, v0 * v0 / (2 * a), 0.0) for k in range(10)]   # then at rest
    assert sm.roll_deceleration(track) == pytest.approx(a, rel=0.02)
    assert sm.roll_deceleration(track[:3]) is None


def test_save_load_and_defaults(tmp_path):
    f = tmp_path / 'cal.yaml'
    m = sm.fit(simulated_shots(n_per_speed=2))
    sm.save(m, path=str(f), note='test')
    loaded = sm.load(str(f))
    a, b = loaded.as_dict(), m.as_dict()
    ta, tb = a.pop('table'), b.pop('table')
    assert a == pytest.approx(b, rel=1e-3)
    assert flat(ta) == pytest.approx(flat(tb), abs=1e-3)
    default = sm.load(str(tmp_path / 'missing.yaml'))
    assert not default.calibrated and default.k == sm.DEFAULTS['k']


def test_csv_round_trip(tmp_path):
    path = str(tmp_path / 'swings.csv')
    shots = simulated_shots(n_per_speed=1)
    for i, s in enumerate(shots):
        sm.append_shot(path, s, 'stopped' if i else 'lost', impact_speed=1.9, track_file=f't{i}.csv')
    back = sm.read_shots(path)
    assert len(back) == len(shots) - 1                       # the 'lost' one is left out
    s, status, impact = back[0]
    assert status == 'stopped' and impact == pytest.approx(1.9)
    assert s.speed == pytest.approx(shots[1].speed) and s.rest == pytest.approx(shots[1].rest, abs=1e-4)
    assert len(s.track) == len(shots[1].track)
    assert len(sm.read_shots(path, statuses=('stopped', 'lost'))) == len(shots)


def test_placement_hint():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    cal = pytest.importorskip('calibrate_swing')
    head = (0.0, -0.95)
    assert cal.placement_hint((-0.03, -0.90), head) == '3 cm forward, 5 cm further out'
    assert cal.placement_hint((0.02, -0.99), head) == '2 cm back, 4 cm closer in'
    assert cal.placement_hint(head, head) == 'no change'


def test_calibration_guides_the_ball_20_cm_ahead_then_back():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    cal = pytest.importorskip('calibrate_swing')
    head = (-0.015, -0.954)
    spot = cal.guide_spot(head, 0.20)
    assert spot == pytest.approx((0.185, -0.954))
    assert cal.guide_spot(head, 0.0) == head
    # ball measured on the spot, slid back 20 cm -> starts at the club head
    assert (spot[0] - 0.20, spot[1]) == pytest.approx(head)


def test_from_base_link():
    import math
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    cal = pytest.importorskip('calibrate_swing')
    assert cal.from_base_link((0, 0, 0), (1, 2)) == pytest.approx((1, 2))
    assert cal.from_base_link((1, 1, math.pi / 2), (-0.015, -0.954)) == pytest.approx(
        (1 + 0.954, 1 - 0.015))


# --- the power-law distance model (after R1) ---

def test_fit_recovers_the_power_of_speed():
    rng = np.random.default_rng(5)
    shots = []
    for s in (0.8, 1.0, 1.5, 2.0, 2.5):
        for _ in range(4):
            d = 1.1 * s ** 1.0 * (1 + rng.normal(0, 0.05))      # R1-like: about linear
            shots.append(sm.Shot(s, (0.0, 0.0), 0.0, (d, 0.0), []))
    m = sm.fit(shots)
    assert m.power == pytest.approx(1.0, abs=0.1)
    assert m.k == pytest.approx(1.1, rel=0.05)
    assert m.distance_sd < 0.08
    assert m.speed_for_distance(m.distance(1.7)) == pytest.approx(1.7)


def test_one_speed_keeps_power_2():
    shots = [sm.Shot(2.0, (0.0, 0.0), 0.0, (d, 0.0), []) for d in (1.8, 1.9, 2.0)]
    m = sm.fit(shots)
    assert m.power == 2.0 and m.k == pytest.approx(1.9 / 4, rel=0.02)


def test_power_is_clamped():
    shots = [sm.Shot(s, (0.0, 0.0), 0.0, (d, 0.0), []) for s, d in ((1.0, 0.1), (2.0, 3.0))]
    k, power = sm.fit_distance([1.0, 2.0], [0.1, 3.0])
    assert power == sm.POWER_RANGE[1]
    assert sm.fit(shots).power == sm.POWER_RANGE[1]


def test_old_files_without_a_power_read_as_power_2(tmp_path):
    f = tmp_path / 'old.yaml'
    f.write_text('k: 0.42\ndecel: 0.1\ndirection_bias: 0.47\ndirection_sd: 0.09\n'
                 'distance_sd: 0.78\nmin_speed: 1.0\nmax_speed: 2.5\nshots: 11\n')
    m = sm.load(str(f))
    assert m.power == 2.0 and m.distance(2.0) == pytest.approx(0.42 * 4)


def test_read_shots_can_skip_shots(tmp_path):
    path = str(tmp_path / 'swings.csv')
    for s in simulated_shots(n_per_speed=1, track=False):
        sm.append_shot(path, s, 'stopped')
    assert len(sm.read_shots(path)) == 4
    kept = sm.read_shots(path, skip={2, 4})
    assert [sh.speed for sh, _, _ in kept] == [1.0, 2.0]


# --- the distance table (after R2: the distance flattens above ~2 rad/s) ---

def flat(table):
    return [v for pair in (table or []) for v in pair]


R2_LIKE = [(0.6, 0.47), (0.8, 0.52), (1.0, 0.90), (1.5, 1.45), (2.0, 1.81), (2.5, 1.76)]


def r2_shots():
    return [sm.Shot(s, (0.0, 0.0), 0.0, (d * (1 + e), 0.0), []) for s, d in R2_LIKE for e in (-0.02, 0.0, 0.02)]


def test_table_follows_a_plateau_and_stays_non_decreasing():
    m = sm.fit(r2_shots())
    assert m.table is not None and len(m.table) == 6
    ds = [d for _, d in m.table]
    assert all(b >= a for a, b in zip(ds, ds[1:]))
    assert m.distance(1.5) == pytest.approx(1.45, abs=0.02)
    # 2.0 and 2.5 pooled: the same distance
    assert m.distance(2.0) == pytest.approx(m.distance(2.5)) == pytest.approx(1.785, abs=0.02)
    assert m.max_distance == pytest.approx(1.785, abs=0.02)
    assert m.distance_sd < 0.05                    # the power law can't do this well
    k, p = sm.fit_distance([s for s, _ in R2_LIKE], [d for _, d in R2_LIKE])
    assert max(abs(k * s ** p / d - 1) for s, d in R2_LIKE) > 0.1


def test_table_speed_for_distance_is_the_slowest_that_reaches_it():
    m = sm.fit(r2_shots())
    assert m.speed_for_distance(1.785) == pytest.approx(2.0)       # not 2.5 (the flat part)
    assert m.speed_for_distance(5.0) == pytest.approx(2.0)          # as far as it goes
    assert m.speed_for_distance(1.2) == pytest.approx(1.0 + 0.5 * (1.2 - 0.9) / 0.55, abs=0.01)
    assert m.speed_for_distance(0.1) == m.min_speed
    assert m.distance(m.speed_for_distance(1.2)) == pytest.approx(1.2, abs=0.01)


def test_table_round_trips_and_old_files_have_none(tmp_path):
    m = sm.fit(r2_shots())
    f = tmp_path / 'cal.yaml'
    sm.save(m, path=str(f))
    back = sm.load(str(f))
    assert flat(back.table) == pytest.approx(flat(m.table), abs=1e-3)
    assert back.distance(1.7) == pytest.approx(m.distance(1.7), abs=1e-3)
    old = tmp_path / 'old.yaml'
    old.write_text('k: 0.5\npower: 2\ndecel: 0.4\ndirection_bias: 0\ndirection_sd: 0.05\n'
                   'distance_sd: 0.1\nmin_speed: 1\nmax_speed: 2\nshots: 3\n')
    assert sm.load(str(old)).table is None and sm.load(str(old)).distance(2.0) == pytest.approx(2.0)


def test_one_speed_has_no_table():
    shots = [sm.Shot(2.0, (0.0, 0.0), 0.0, (d, 0.0), []) for d in (1.8, 1.9)]
    assert sm.fit(shots).table is None
