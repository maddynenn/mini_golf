"""Tests for the course settings loaded from config/course.yaml."""
import importlib
import math

import pytest

from mini_golf import paths
from mini_golf.game import course


def load_course(monkeypatch, tmp_path, text):
    """course, reloaded from a course.yaml with the given text."""
    f = tmp_path / 'course.yaml'
    f.write_text(text)
    monkeypatch.setattr(paths, 'COURSE_FILE', str(f))
    return importlib.reload(course)


@pytest.fixture(autouse=True)
def restore_course():
    yield
    importlib.reload(course)    # back to the real config/course.yaml


def test_target_is_a_map_point():
    assert len(course.TARGET) == 2
    assert all(isinstance(c, float) and math.isfinite(c) for c in course.TARGET)


def test_fallback_ball_distance():
    assert course.FALLBACK_BALL_DISTANCE == 1.5


def test_default_target_shape_is_a_bowling_pin():
    shape = course.TARGET_SHAPE
    assert shape.name == 'bowling_pin' and shape.colour == 'white'
    assert shape.height == pytest.approx(0.381)
    assert shape.max_diameter == pytest.approx(0.121)


def test_new_keys(monkeypatch, tmp_path):
    c = load_course(monkeypatch, tmp_path,
                    'use_map: true\ntarget: [1.0, 2.0]\ntarget_from_start: [4.0, 0.5]\n'
                    'fallback_ball_distance: 1.5\n')
    assert c.TARGET == (1.0, 2.0) and c.TARGET_FROM_START == (4.0, 0.5)
    assert c.world_frame() == 'map'
    assert c.target_position() == (1.0, 2.0)
    assert c.TARGET_SHAPE == c.DEFAULT_TARGET_SHAPE


def test_old_hole_keys_still_work(monkeypatch, tmp_path):
    c = load_course(monkeypatch, tmp_path,
                    'use_map: false\nhole: [1.0, 2.0]\nhole_from_start: [3.0, -1.0]\n'
                    'fallback_ball_distance: 1.5\n')
    assert c.TARGET == (1.0, 2.0) and c.HOLE == (1.0, 2.0)
    assert c.TARGET_FROM_START == (3.0, -1.0)
    assert c.world_frame() == 'odom'


def test_target_position_in_the_test_room_needs_the_start_pose(monkeypatch, tmp_path):
    c = load_course(monkeypatch, tmp_path,
                    'use_map: false\ntarget: [9.0, 9.0]\ntarget_from_start: [3.0, 1.0]\n'
                    'fallback_ball_distance: 1.5\n')
    assert c.target_position((1.0, 2.0, 0.0)) == pytest.approx((4.0, 3.0))
    with pytest.raises(ValueError):
        c.target_position()


def test_target_shape_block_overrides_some_fields(monkeypatch, tmp_path):
    c = load_course(monkeypatch, tmp_path,
                    'target: [0, 0]\nfallback_ball_distance: 1.5\n'
                    'target_shape:\n  name: bottle\n  height: 0.25\n')
    assert c.TARGET_SHAPE.name == 'bottle' and c.TARGET_SHAPE.height == 0.25
    assert c.TARGET_SHAPE.max_diameter == c.DEFAULT_TARGET_SHAPE.max_diameter


def test_target_shape_unknown_key_fails(monkeypatch, tmp_path):
    with pytest.raises(KeyError):
        load_course(monkeypatch, tmp_path,
                    'target: [0, 0]\nfallback_ball_distance: 1.5\ntarget_shape:\n  hieght: 1\n')


def test_save_target_rewrites_only_the_target_line(tmp_path):
    f = tmp_path / 'course.yaml'
    f.write_text('# comment about the target\ntarget: [25.0, 14.0]\n\n'
                 '# other setting\nfallback_ball_distance: 1.5\n')
    course.save_target(25.69478416442871, 6.451064109802246, path=str(f))
    assert f.read_text() == ('# comment about the target\ntarget: [25.695, 6.451]\n\n'
                             '# other setting\nfallback_ball_distance: 1.5\n')


def test_save_target_replaces_an_old_hole_line(tmp_path):
    f = tmp_path / 'course.yaml'
    f.write_text('hole: [25.0, 14.0]\nfallback_ball_distance: 1.5\n')
    course.save_hole(1.0, 2.0, path=str(f))     # old name still works
    assert f.read_text() == 'target: [1.000, 2.000]\nfallback_ball_distance: 1.5\n'


def test_save_target_without_target_line_fails(tmp_path):
    f = tmp_path / 'course.yaml'
    f.write_text('fallback_ball_distance: 1.5\n')
    with pytest.raises(ValueError):
        course.save_target(1.0, 2.0, path=str(f))
