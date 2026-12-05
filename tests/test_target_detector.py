"""Tests for finding the bowling pin (P3), on synthetic camera points and lidar scans."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

td = pytest.importorskip('mini_golf.perception.target_detector')

PIN = SimpleNamespace(name='bowling_pin', height=0.381, max_diameter=0.121, base_diameter=0.052,
                      diameter_at_ball_height=0.07, colour='white')


def pin_radius(z):
    """Rough bowling pin profile: 3.5 cm radius at the floor, 6 cm at 11 cm up, 2.5 cm neck."""
    if z < 0.11:
        return 0.035 + (0.06 - 0.035) * z / 0.11
    if z < 0.25:
        return 0.06 - (0.06 - 0.025) * (z - 0.11) / 0.14
    return 0.025 + 0.01 * math.sin((z - 0.25) / 0.13 * math.pi)


def visible_surface(center, sensor, heights, n_around=25, radius=None):
    """Points on the half of an upright object facing the sensor."""
    cx, cy = center
    toward = math.atan2(sensor[1] - cy, sensor[0] - cx)
    pts = []
    for z in heights:
        r = radius if radius is not None else pin_radius(z)
        for a in np.linspace(toward - math.pi / 2, toward + math.pi / 2, n_around):
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a), z))
    return np.array(pts).T


CAMERA = (0.0, 0.0)
EXPECTED = (2.0, 0.3)


def test_camera_finds_the_pin_and_corrects_for_its_hidden_back():
    pts = visible_surface((2.05, 0.25), CAMERA, np.linspace(0.0, 0.38, 30))
    est = td.camera_estimate(pts, EXPECTED, CAMERA, PIN)
    assert est == pytest.approx((2.05, 0.25), abs=0.015)


def test_camera_ignores_a_white_wall_and_a_low_box():
    wall_y = np.linspace(-0.3, 0.9, 60)
    wall = np.array([(2.4, y, z) for y in wall_y for z in np.linspace(0, 0.5, 10)]).T
    box = visible_surface((1.8, 0.35), CAMERA, np.linspace(0.0, 0.12, 8), radius=0.06)
    assert td.camera_estimate(wall, EXPECTED, CAMERA, PIN) is None
    assert td.camera_estimate(box, EXPECTED, CAMERA, PIN) is None


def test_camera_ignores_a_pin_far_from_where_it_should_be():
    pts = visible_surface((3.5, 1.5), CAMERA, np.linspace(0.0, 0.38, 30))
    assert td.camera_estimate(pts, EXPECTED, CAMERA, PIN) is None


def test_camera_finds_the_pin_next_to_a_wall():
    pin = visible_surface((2.0, 0.3), CAMERA, np.linspace(0.0, 0.38, 30))
    wall = np.array([(2.5, y, z) for y in np.linspace(-0.2, 0.8, 40) for z in (0.05, 0.3)]).T
    est = td.camera_estimate(np.hstack([pin, wall]), EXPECTED, CAMERA, PIN)
    assert est == pytest.approx((2.0, 0.3), abs=0.015)


def scan_of(objects, lidar=(0.0, 0.0), step=math.radians(0.5)):
    """Lidar returns (x, y) in scan order for circles [(x, y, r)] and walls x = c."""
    pts = []
    for i in range(int(2 * math.pi / step)):
        a = -math.pi + i * step
        dx, dy = math.cos(a), math.sin(a)
        best = None
        for kind, *p in objects:
            if kind == 'circle':
                cx, cy, r = p
                fx, fy = lidar[0] - cx, lidar[1] - cy
                b = fx * dx + fy * dy
                c = fx * fx + fy * fy - r * r
                disc = b * b - c
                t = -b - math.sqrt(disc) if disc >= 0 else None
            else:                                   # wall x = c
                t = (p[0] - lidar[0]) / dx if abs(dx) > 1e-9 else None
            if t is not None and t > 0 and (best is None or t < best):
                best = t
        if best is not None and best < 8.0:
            pts.append((lidar[0] + best * dx, lidar[1] + best * dy))
    return pts


def test_lidar_finds_the_pin():
    pts = scan_of([('circle', 2.05, 0.25, 0.06), ('wall', 4.0)])
    est = td.lidar_estimate(pts, EXPECTED, (0.0, 0.0), PIN)
    assert est == pytest.approx((2.05, 0.25), abs=0.015)


def test_lidar_ignores_a_box_of_the_wrong_width():
    pts = scan_of([('circle', 2.0, 0.3, 0.2), ('wall', 4.0)])
    assert td.lidar_estimate(pts, EXPECTED, (0.0, 0.0), PIN) is None


def test_fuse_rules():
    e = (2.0, 0.3)
    both = td.fuse(e, (2.01, 0.30), (2.03, 0.30))
    assert both.source == 'camera+lidar' and (both.x, both.y) == pytest.approx((2.02, 0.30))
    disagree = td.fuse(e, (2.01, 0.30), (2.20, 0.30))
    assert disagree.source == 'camera' and disagree.x == pytest.approx(2.01)
    assert td.fuse(e, None, (2.1, 0.3)).source == 'lidar'
    far = td.fuse(e, (3.0, 0.3), None)                       # beyond MATCH_RADIUS
    assert far.source == 'config' and (far.x, far.y) == e
    assert td.fuse(e).source == 'config'


def test_exclusion_for_ball_detection():
    ex = td.exclusion((2.0, 0.3), PIN)
    assert (ex.x, ex.y) == (2.0, 0.3)
    assert ex.radii[0] < ex.radii[1] < ex.radii[2]       # base < at the ball < widest
    assert ex.radii[1] > 0.035


def test_measure_target_takes_the_median(monkeypatch):
    readings = iter([td.TargetEstimate(2.00, 0.30, 'camera', (2.00, 0.30), None),
                     td.TargetEstimate(0.0, 0.0, 'config', None, None),
                     td.TargetEstimate(2.02, 0.31, 'camera+lidar', (2.02, 0.31), (2.02, 0.31)),
                     td.TargetEstimate(2.01, 0.30, 'camera', (2.01, 0.30), None)])
    monkeypatch.setattr(td, 'locate_target', lambda *a, **k: next(readings))
    monkeypatch.setattr(td.ball_detector, 'wait_for_fresh_frames', lambda n, t: True)
    est = td.measure_target(None, EXPECTED, PIN, 'odom', n=4)
    assert (est.x, est.y) == pytest.approx((2.01, 0.30)) and est.source == 'camera'
    assert est.lidar == pytest.approx((2.02, 0.31))


def test_lidar_finds_a_far_pin_only_a_few_beams_wide():
    # 3.5 m away, 10.6 cm across at lidar height, 0.5 deg beams: only ~3 returns
    far = (3.5, 0.0)
    pts = scan_of([('circle', far[0], far[1], 0.053), ('wall', 6.0)])
    assert 2 <= sum(1 for p in pts if math.hypot(p[0] - far[0], p[1] - far[1]) < 0.1) <= 4
    est = td.lidar_estimate(pts, far, (0.0, 0.0), PIN, beam_spacing=math.radians(0.5))
    assert est == pytest.approx(far, abs=0.03)
