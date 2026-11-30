"""Tests for the course settings loaded from config/course.yaml."""
import math

from mini_golf.game import course


def test_hole_is_a_map_point():
    assert len(course.HOLE) == 2
    assert all(isinstance(c, float) and math.isfinite(c) for c in course.HOLE)


def test_hole_matches_pre_restructure_value():
    assert course.HOLE == (25.0, 14.0)
    assert course.FALLBACK_BALL_DISTANCE == 1.5
