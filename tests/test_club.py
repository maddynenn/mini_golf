"""Tests for the club head position against arm extension (M3)."""
import math

import pytest

club = pytest.importorskip('mini_golf.manipulation.club')


def test_formula_matches_the_hand_measurements():
    assert club.formula_point(0.2) == pytest.approx((-0.015, -(0.1441 + 0.2 + 0.6096)))


def test_no_measurements_uses_the_formula():
    m = club.ClubModel()
    assert not m.measured
    for e in (0.0, 0.2, 0.45):
        assert m.head(e) == pytest.approx(club.formula_point(e))


def test_fit_through_measured_points_and_inverse():
    pts = [(0.05, 0.010, -0.80), (0.2, 0.012, -0.95), (0.45, 0.016, -1.20)]
    m = club.ClubModel(pts)
    assert m.head(0.2) == pytest.approx((0.012, -0.95), abs=0.002)
    assert m.extension_for(-1.0) == pytest.approx(0.25, abs=0.005)


def test_one_point_uses_the_formula_slope():
    m = club.ClubModel([(0.2, 0.02, -0.90)])
    assert m.head(0.3) == pytest.approx((0.02, -1.00))


def test_extension_is_clamped_to_the_arm():
    m = club.ClubModel()
    assert m.extension_for(0.0) == club.EXTENSION_MIN       # too close in
    assert m.extension_for(-5.0) == club.EXTENSION_MAX      # too far out


def test_save_and_load_round_trip(tmp_path):
    f = tmp_path / 'club.yaml'
    m = club.ClubModel([(0.05, 0.01, -0.80), (0.3, 0.012, -1.05)], face_angle=0.05)
    club.save(m, path=str(f), note='test')
    loaded = club.load(str(f))
    assert loaded.points == pytest.approx(m.points) and loaded.face_angle == pytest.approx(0.05)
    assert loaded.head(0.2) == pytest.approx(m.head(0.2), abs=1e-3)


def test_load_missing_file_is_the_formula(tmp_path):
    assert not club.load(str(tmp_path / 'none.yaml')).measured


@pytest.mark.parametrize('along,expected', [((0.0, -1.1), 0.0),       # face runs along -y
                                            ((0.0, -0.8), 0.0),       # slid the other way
                                            ((0.017, -1.098), 0.17)])  # face turned ~10 deg
def test_face_angle_points_forward(along, expected):
    a = club.face_angle_from((0.0, -1.0), along)
    assert a == pytest.approx(expected, abs=0.01)
    assert math.cos(a) > 0


def test_head_from_ball_placed_20_cm_ahead():
    # measure_club.py: ball 20 cm in front (+x) of touching the club face
    head = club.formula_point(0.2)
    ball = (head[0] + 0.20, head[1])
    assert club.head_from_ball(ball, 0.20) == pytest.approx(head)
    assert club.head_from_ball(ball) == pytest.approx(ball)        # ahead=0: touching


def test_face_angle_unchanged_by_the_20_cm_offset():
    middle, along = (0.0, -0.95), (0.0099, -1.05)                  # slid ~10 cm along a tilted face
    shifted = [club.head_from_ball((p[0] + 0.20, p[1]), 0.20) for p in (middle, along)]
    assert club.face_angle_from(*shifted) == pytest.approx(club.face_angle_from(middle, along))
    raw = [(p[0] + 0.20, p[1]) for p in (middle, along)]           # the script uses raw readings
    assert club.face_angle_from(*raw) == pytest.approx(club.face_angle_from(middle, along))
