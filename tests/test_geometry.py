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
arm = pytest.importorskip('mini_golf.manipulation.arm')


def quiet_node():
    logger = SimpleNamespace(info=lambda *a: None, warn=lambda *a: None,
                             error=lambda *a: None)
    return SimpleNamespace(get_logger=lambda: logger)


# --- shot_pose: where the robot stands to hit the ball toward the target ---

def head_in_map(pose, head_xy=None):
    """Where the club head is at impact, in the map frame, for a robot pose."""
    hx, hy = head_xy or moving.CLUB_HEAD_AT_IMPACT
    x, y, yaw = pose
    return (x + math.cos(yaw) * hx - math.sin(yaw) * hy,
            y + math.sin(yaw) * hx + math.cos(yaw) * hy)


def test_shot_pose_ball_to_the_right_facing_target():
    # Target straight ahead (+x): robot faces +x, ball 1 m off its right side (-y).
    x, y, yaw = moving.shot_pose((0.0, 0.0), (5.0, 0.0), head_xy=(0.0, -1.0), bias=0.0)
    assert (x, y, yaw) == pytest.approx((0.0, 1.0, 0.0))


def test_shot_pose_other_direction():
    # Target straight up (+y): robot faces +y, so its right side is +x.
    x, y, yaw = moving.shot_pose((1.0, 1.0), (1.0, 3.0), head_xy=(0.0, -1.0), bias=0.0)
    assert (x, y, yaw) == pytest.approx((0.0, 1.0, math.pi / 2))


@pytest.mark.parametrize('ball,target', [((0.3, -1.2), (4.0, 2.5)), ((-3.0, 1.0), (-5.0, -2.0)),
                                       ((25.0, 14.0), (21.0, 14.6))])
def test_shot_pose_club_head_on_ball_facing_target(ball, target):
    pose = moving.shot_pose(ball, target, bias=0.0)
    assert head_in_map(pose) == pytest.approx(ball)
    # facing the target, so the club (moving forward) sends the ball toward it
    to_target = math.atan2(target[1] - ball[1], target[0] - ball[0])
    assert math.cos(pose[2] - to_target) == pytest.approx(1.0)


def test_club_head_at_impact_from_measurements():
    # config/club.yaml (measure_club.py) if it exists, else the hand measurements
    # (tests/test_club.py checks the formula: 0.1441 + 0.2 + 0.6096 out)
    swing = pytest.importorskip('mini_golf.manipulation.swing')
    from mini_golf.manipulation import club
    assert moving.CLUB_HEAD_AT_IMPACT == pytest.approx(club.club_head_at_impact(swing.ARM_EXTENSION))
    assert moving.CLUB_HEAD_AT_IMPACT[1] < -0.5             # on the robot's right side


def test_shot_pose_ball_on_target():
    with pytest.raises(ValueError):
        moving.shot_pose((1.0, 1.0), (1.0, 1.0))


def test_swing_height_puts_gripper_tip_at_swing_tip_height():
    swing = pytest.importorskip('mini_golf.manipulation.swing')
    from mini_golf import robot_specs as rs
    assert swing.LIFT_HEIGHT + rs.GRIPPER_TIP_ABOVE_LIFT == pytest.approx(rs.SWING_TIP_HEIGHT)
    club_bottom = swing.LIFT_HEIGHT + rs.GRIPPER_TIP_ABOVE_LIFT - rs.CLUB_DROP
    assert 0.0 < club_bottom < 0.05            # off the floor, below the ball's middle


def test_basket_limit_keeps_gripper_tip_at_80_cm():
    from mini_golf import robot_specs as rs
    assert arm.MIN_LIFT + rs.GRIPPER_TIP_ABOVE_LIFT == pytest.approx(0.80)
    assert arm.LIFT_TOP >= arm.MIN_LIFT        # the tuck raises at least that high


def test_clamp_allows_lower_swing_lift():
    swing = pytest.importorskip('mini_golf.manipulation.swing')
    pose = {'joint_lift': swing.LIFT_HEIGHT}
    assert arm.clamp_to_limits(quiet_node(), pose, min_lift=swing.SWING_MIN_LIFT) == pose
    assert arm.clamp_to_limits(quiet_node(), pose)['joint_lift'] == arm.MIN_LIFT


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


def test_depth_at_mostly_invalid_is_rejected():
    # A robot part too close for the depth camera: most of the patch has no depth,
    # only a few floor pixels around it do. That must not count as a reading.
    depth = np.zeros((20, 20), np.uint16)
    depth[8, 8] = depth[8, 12] = depth[12, 8] = 1400
    assert detection._depth_at(depth, 10, 10) is None


def test_confirm_rejects_flipping_detections(monkeypatch):
    # Same view, the detector alternates between the ball and a false blob 1.9 m away.
    readings = iter([(28.73, 12.01), (27.55, 13.50)])
    monkeypatch.setattr(scan, '_fresh_frames', lambda node: True)
    monkeypatch.setattr(scan.ball_detector, 'find_ball', lambda node, **kw: next(readings))
    assert scan._confirm(quiet_node(), (27.55, 13.50)) is None


def test_confirm_accepts_steady_detections(monkeypatch):
    readings = iter([(1.01, 2.0), (0.99, 2.0)])
    monkeypatch.setattr(scan, '_fresh_frames', lambda node: True)
    monkeypatch.setattr(scan.ball_detector, 'find_ball', lambda node, **kw: next(readings))
    assert scan._confirm(quiet_node(), (1.0, 2.0)) == pytest.approx((1.0, 2.0))


def test_depth_at_clips_to_image():
    depth = np.full((10, 10), 800, np.uint16)
    assert detection._depth_at(depth, 0, 9, r=3) == pytest.approx(0.8)


# --- head sweep ---

def test_pan_positions_cover_range_right_to_left():
    pans = scan._pan_positions()
    assert pans[0] == pytest.approx(scan.SCAN_PAN_START)             # right first...
    assert -2.0 < scan.SCAN_PAN_START < -1.2                         # ...beside the robot, not behind
    assert pans[-1] == pytest.approx(scan.PAN_MAX)
    steps = [b - a for a, b in zip(pans, pans[1:])]
    assert all(0 < s <= scan.PAN_STEP + 1e-9 for s in steps)
    assert max(steps) - min(steps) == pytest.approx(0.0, abs=1e-9)


# --- arm limits ---

def test_clamp_to_limits_clamps_low_values():
    pose = {'joint_lift': 0.1, 'joint_wrist_pitch': -3.0, 'joint_wrist_yaw': 1.0}
    safe = arm.clamp_to_limits(quiet_node(), pose)
    assert safe == {'joint_lift': arm.MIN_LIFT, 'joint_wrist_pitch': arm.MIN_WRIST_PITCH,
                    'joint_wrist_yaw': 1.0}
    assert pose['joint_lift'] == 0.1        # input not modified


def test_clamp_to_limits_leaves_safe_pose():
    pose = {'joint_lift': 0.9, 'wrist_extension': 0.2}
    assert arm.clamp_to_limits(quiet_node(), pose) == pose


# --- ball obstacle for Nav2 ---

def test_ball_obstacle_points_around_ball_in_height_window():
    bo = pytest.importorskip('mini_golf.navigation.ball_obstacle')
    pts = bo.points((27.5, 13.5))
    assert pts[0] == pytest.approx((27.5, 13.5, bo.POINT_HEIGHT))
    assert all(math.hypot(x - 27.5, y - 13.5) <= bo.SPREAD + 1e-9 for x, y, _ in pts)
    assert all(0.0 < z < 2.0 for _, _, z in pts)    # nav2_params ball min/max_obstacle_height


# --- test mode: target from the start pose, odometry route around the ball ---

def test_target_from_start_ahead_and_left():
    course = pytest.importorskip('mini_golf.game.course')
    old = course.TARGET_FROM_START
    try:
        course.TARGET_FROM_START = (3.0, 1.0)
        assert course.target_from_start((1.0, 2.0, 0.0)) == pytest.approx((4.0, 3.0))
        # facing +y: ahead is +y, left is -x
        assert course.target_from_start((0.0, 0.0, math.pi / 2)) == pytest.approx((-1.0, 3.0))
    finally:
        course.TARGET_FROM_START = old


def test_world_pose_odom_uses_the_driver_odometry():
    goal = pytest.importorskip('mini_golf.navigation.goal')
    node = SimpleNamespace(get_robot_floor_pose_xya=lambda: ([1.0, 2.0, 0.5], None))
    assert goal.world_pose(node, 'odom') == (1.0, 2.0, 0.5)
    with pytest.raises(ValueError):
        goal.world_pose(node, 'base_link')


@pytest.mark.parametrize('use_map,expected', [(True, 'nav2'), (False, 'odom')])
def test_line_up_picks_the_driver_for_the_mode(monkeypatch, use_map, expected):
    calls = []
    monkeypatch.setattr(moving.course, 'USE_MAP', use_map)
    monkeypatch.setattr(moving, 'line_up_with_ball', lambda *a: calls.append('nav2') or True)
    monkeypatch.setattr(moving, 'line_up_with_ball_odom', lambda *a: calls.append('odom') or True)
    assert moving.line_up(None, (0.0, 0.0), (1.0, 0.0))
    assert calls == [expected]


def test_route_straight_when_ball_is_clear():
    od = pytest.importorskip('mini_golf.navigation.odom_drive')
    assert od.route((0.0, 0.0), (2.0, 0.0), ball_xy=(1.0, 2.0)) == [(2.0, 0.0)]
    assert od.route((0.0, 0.0), (2.0, 0.0)) == [(2.0, 0.0)]


@pytest.mark.parametrize('ball', [(1.0, 0.0), (1.0, 0.1), (1.0, -0.2), (0.5, 0.3)])
def test_route_goes_around_ball(ball):
    od = pytest.importorskip('mini_golf.navigation.odom_drive')
    start, goal_xy = (0.0, 0.0), (2.0, 0.0)
    pts = od.route(start, goal_xy, ball_xy=ball)
    assert pts[-1] == goal_xy and len(pts) == 2
    legs = [start] + pts
    for a, b in zip(legs, legs[1:]):
        assert od.segment_distance(ball, a, b) >= od.AVOID_RADIUS - 1e-9


def test_route_to_real_shot_pose_avoids_ball():
    # Robot starts facing the ball 2 m ahead; the shot pose is beside the ball.
    od = pytest.importorskip('mini_golf.navigation.odom_drive')
    ball, target = (2.0, 0.0), (4.0, 0.0)
    gx, gy, _ = moving.shot_pose(ball, target)
    pts = od.route((0.0, 0.0), (gx, gy), ball_xy=ball)
    legs = [(0.0, 0.0)] + pts
    assert all(od.segment_distance(ball, a, b) >= od.AVOID_RADIUS - 1e-9 for a, b in zip(legs, legs[1:]))



# --- the swing's leftward bias, staging and pre-impact poses (N2, N4) ---

def test_shot_pose_turns_right_by_the_bias():
    ball, target = (1.0, 0.0), (4.0, 0.0)
    bias = math.radians(28)
    x, y, yaw = moving.shot_pose(ball, target, head_xy=(0.0, -0.75), bias=bias)
    assert yaw == pytest.approx(-bias)                     # faces 28 deg right of the target
    # the club head (0, -0.75 in base_link) is still on the ball
    c, s = math.cos(yaw), math.sin(yaw)
    assert (x + c * 0.0 - s * -0.75, y + s * 0.0 + c * -0.75) == pytest.approx(ball)
    # and the ball, leaving bias left of the heading, goes at the target
    assert yaw + bias == pytest.approx(math.atan2(target[1] - ball[1], target[0] - ball[0]))


def test_shot_pose_uses_the_calibrated_bias_by_default():
    from mini_golf.game import shot_model
    _, _, yaw = moving.shot_pose((0.0, 0.0), (3.0, 0.0))
    assert yaw == pytest.approx(-shot_model.MODEL.direction_bias)


def test_staging_and_pre_impact_poses_are_back_along_the_heading():
    pose = (2.0, 1.0, math.pi / 2)
    assert moving.staging_pose(pose) == pytest.approx((2.0, 1.0 - moving.STAGING_BACKOFF, math.pi / 2))
    assert moving.pre_impact_pose(pose, 0.2) == pytest.approx((2.0, 0.8, math.pi / 2))


def test_staging_problem():
    ob = pytest.importorskip('mini_golf.world.obstacles')
    g = ob.ObstacleGrid.empty((0.0, 0.0), size=6.0)
    assert moving.staging_problem(g, (0.0, 0.0, 0.0), (1.0, 0.0)) == ''
    assert 'on the ball' in moving.staging_problem(g, (0.0, 0.0, 0.0), (0.2, 0.0))
    g.add_points([(0.1, 0.0)], now=0.0)                  # an obstacle under the pose
    assert 'not free' in moving.staging_problem(g, (0.0, 0.0, 0.0), (1.0, 0.0))
