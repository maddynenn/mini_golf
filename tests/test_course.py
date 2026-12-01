"""Tests for the course settings loaded from config/course.yaml."""
import math

from mini_golf.game import course


def test_hole_is_a_map_point():
    assert len(course.HOLE) == 2
    assert all(isinstance(c, float) and math.isfinite(c) for c in course.HOLE)


def test_fallback_ball_distance():
    assert course.FALLBACK_BALL_DISTANCE == 1.5


def test_save_hole_rewrites_only_the_hole_line(tmp_path):
    f = tmp_path / 'course.yaml'
    f.write_text('# comment about the hole\nhole: [25.0, 14.0]\n\n'
                 '# other setting\nfallback_ball_distance: 1.5\n')
    course.save_hole(25.69478416442871, 6.451064109802246, path=str(f))
    assert f.read_text() == ('# comment about the hole\nhole: [25.695, 6.451]\n\n'
                             '# other setting\nfallback_ball_distance: 1.5\n')


def test_save_hole_without_hole_line_fails(tmp_path):
    f = tmp_path / 'course.yaml'
    f.write_text('fallback_ball_distance: 1.5\n')
    try:
        course.save_hole(1.0, 2.0, path=str(f))
    except ValueError:
        return
    raise AssertionError('expected ValueError')
