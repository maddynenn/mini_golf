"""Tests for the pure geometry helpers used to find the ball, line up and swing.

Needs the ROS environment (source ~/ament_ws/install/setup.bash).
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

detection = pytest.importorskip('mini_golf.perception.ball_detector')
moving = pytest.importorskip('mini_golf.game.shot')
scan = pytest.importorskip('mini_golf.perception.ball_search')
swing = pytest.importorskip('mini_golf.manipulation.swing')


def quiet_node():
    logger = SimpleNamespace(info=lambda *a: None, warn=lambda *a: None,
                             error=lambda *a: None)
    return SimpleNamespace(get_logger=lambda: logger)


# --- shot_pose: where the robot stands to hit the ball toward the hole ---

def test_shot_pose_behind_ball_facing_hole():
    x, y, yaw = moving.shot_pose((0.0, 0.0), (1.0, 0.0), dist=0.5)
    assert (x, y, yaw) == pytest.approx((-0.5, 0.0, 0.0))


def test_shot_pose_other_direction():
    x, y, yaw = moving.shot_pose((1.0, 1.0), (1.0, 3.0), dist=0.5)
    assert (x, y, yaw) == pytest.approx((1.0, 0.5, math.pi / 2))


def test_shot_pose_default_distance():
    x, y, _ = moving.shot_pose((2.0, 2.0), (5.0, 6.0))
    assert math.hypot(x - 2.0, y - 2.0) == pytest.approx(moving.SHOT_DISTANCE)


@pytest.mark.parametrize('ball,hole', [((0.3, -1.2), (4.0, 2.5)), ((-3.0, 1.0), (-5.0, -2.0)),
                                       ((25.0, 14.0), (21.0, 14.6))])
def test_shot_pose_on_line_through_ball_and_hole(ball, hole):
    x, y, yaw = moving.shot_pose(ball, hole)
    # robot -> ball and ball -> hole point the same way, and the robot faces it
    to_ball = math.atan2(ball[1] - y, ball[0] - x)
    to_hole = math.atan2(hole[1] - ball[1], hole[0] - ball[0])
    assert math.cos(to_ball - to_hole) == pytest.approx(1.0)
    assert math.cos(yaw - to_hole) == pytest.approx(1.0)


def test_shot_pose_ball_on_hole():
    with pytest.raises(ValueError):
        moving.shot_pose((1.0, 1.0), (1.0, 1.0))


# --- camera maths ---

INFO = SimpleNamespace(k=[300.0, 0.0, 200.0, 0.0, 310.0, 120.0, 0.0, 0.0, 1.0])


def test_deproject_centre_pixel():
    assert detection._deproject(INFO, 200, 120, 2.0) == pytest.approx((0.0, 0.0, 2.0))


def test_deproject_offset_pixel():
    x, y, z = detection._deproject(INFO, 260, 89, 1.5)
    assert (x, y, z) == pytest.approx((60 * 1.5 / 300.0, -31 * 1.5 / 310.0, 1.5))


def test_surface_to_center_moves_along_ray():
    p = (0.3, -0.2, 1.1)
    c = detection._surface_to_center(p, 0.02)
    assert np.linalg.norm(c) == pytest.approx(np.linalg.norm(p) + 0.02)
    assert np.cross(p, c) == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)


def test_surface_to_center_origin_unchanged():
    assert detection._surface_to_center((0.0, 0.0, 0.0), 0.02) == (0.0, 0.0, 0.0)


def test_depth_at_millimetres():
    depth = np.full((20, 20), 1500, np.uint16)
    assert detection._depth_at(depth, 10, 10) == pytest.approx(1.5)


def test_depth_at_metres_ignores_invalid():
    depth = np.full((20, 20), 2.0, np.float32)
    depth[9, 9] = np.nan
    depth[10, 10] = 0.0
    depth[11, 11] = 50.0
    assert detection._depth_at(depth, 10, 10) == pytest.approx(2.0)


def test_depth_at_no_valid_reading():
    assert detection._depth_at(np.zeros((20, 20), np.uint16), 5, 5) is None


def test_depth_at_clips_to_image():
    depth = np.full((10, 10), 800, np.uint16)
    assert detection._depth_at(depth, 0, 9, r=3) == pytest.approx(0.8)


# --- head sweep ---

def test_pan_positions_cover_range():
    pans = scan._pan_positions()
    assert pans[0] == pytest.approx(scan.PAN_MAX)
    assert pans[-1] == pytest.approx(scan.PAN_MIN)
    steps = [a - b for a, b in zip(pans, pans[1:])]
    assert all(0 < s <= scan.PAN_STEP + 1e-9 for s in steps)
    assert max(steps) - min(steps) == pytest.approx(0.0, abs=1e-9)


# --- arm limits ---

def test_clamp_to_limits_clamps_low_values():
    pose = {'joint_lift': 0.1, 'joint_wrist_pitch': -3.0, 'joint_wrist_yaw': 1.0}
    safe = swing.clamp_to_limits(quiet_node(), pose)
    assert safe == {'joint_lift': swing.MIN_LIFT, 'joint_wrist_pitch': swing.MIN_WRIST_PITCH,
                    'joint_wrist_yaw': 1.0}
    assert pose['joint_lift'] == 0.1        # input not modified


def test_clamp_to_limits_leaves_safe_pose():
    pose = {'joint_lift': 0.9, 'wrist_extension': 0.2}
    assert swing.clamp_to_limits(quiet_node(), pose) == pose
