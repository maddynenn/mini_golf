"""Tests for pointing the head (P1). The conventions were also checked against
forward kinematics on the robot's URDF (stretch_description): pan_tilt_for()
aims the camera's optical axis within 1 degree of the point."""
import math
from types import SimpleNamespace

import pytest

head = pytest.importorskip('mini_golf.perception.head')

PAN_AXIS = (-0.03, 0.02, 1.30)     # roughly where the Stretch 3's head is in base_link
TILT_AXIS = (-0.02, 0.04, 1.27)


def test_straight_ahead_on_the_floor_looks_forward_and_down():
    pan, tilt = head.pan_tilt_for((1.0, 0.02, 0.0), PAN_AXIS, TILT_AXIS)
    assert pan == pytest.approx(math.atan2(0.0, 1.03), abs=0.02)
    assert tilt == pytest.approx(-math.atan2(1.27, math.hypot(1.02, 0.02)), abs=1e-6)
    assert tilt < 0


def test_left_is_positive_pan_right_is_negative():
    left, _ = head.pan_tilt_for((1.0, 1.0, 0.0), PAN_AXIS, TILT_AXIS)
    right, _ = head.pan_tilt_for((0.0, -1.0, 0.0), PAN_AXIS, TILT_AXIS)
    assert left == pytest.approx(math.pi / 4, abs=0.05)
    assert right == pytest.approx(-math.pi / 2, abs=0.05)
    # straight left is just past the pan limit (1.5 rad), so it stops there
    far_left, _ = head.pan_tilt_for((0.0, 1.0, 0.0), PAN_AXIS, TILT_AXIS)
    assert far_left == head.PAN_MAX


def test_behind_the_robot_turns_round_the_right_side():
    # Pan can only reach 1.5 rad to the left, so straight back is -pi (round the right).
    pan, _ = head.pan_tilt_for((-1.0, 0.0, 0.0), PAN_AXIS, TILT_AXIS)
    assert pan == pytest.approx(-math.pi, abs=0.05)


@pytest.mark.parametrize('angle,expected', [(0.3, 0.3), (2.0, head.PAN_MIN), (-3.5, -3.5),
                                            (2.6, 2.6 - 2 * math.pi), (1.6, head.PAN_MAX)])
def test_choose_pan_wraps_into_range_or_clamps(angle, expected):
    assert head.choose_pan(angle) == pytest.approx(expected)


def test_tilt_is_clamped():
    _, tilt = head.pan_tilt_for((-0.02, 0.04, 0.0), PAN_AXIS, TILT_AXIS)  # straight under the head
    assert tilt == head.TILT_MIN
    _, tilt = head.pan_tilt_for((0.5, 0.0, 5.0), PAN_AXIS, TILT_AXIS)    # high above
    assert tilt == head.TILT_MAX


K = [300.0, 0.0, 120.0, 0.0, 300.0, 212.0, 0.0, 0.0, 1.0]   # raw frame 240 x 424 (sideways)


def test_pixel_correction_at_the_centre_is_zero():
    assert head.pixel_correction(120.0, 212.0, K) == pytest.approx((0.0, 0.0))


def test_pixel_correction_on_the_sideways_camera():
    # raw +u is world "down": the head should tilt down (negative)
    d_pan, d_tilt = head.pixel_correction(150.0, 212.0, K)
    assert d_pan == pytest.approx(0.0) and d_tilt == pytest.approx(-math.atan(30 / 300))
    # raw -v is world "right": the head should pan right (negative)
    d_pan, d_tilt = head.pixel_correction(120.0, 182.0, K)
    assert d_tilt == pytest.approx(0.0) and d_pan == pytest.approx(-math.atan(30 / 300))


def test_pixel_correction_upright_camera():
    d_pan, d_tilt = head.pixel_correction(150.0, 242.0, K, rotated_ccw=False)
    assert d_pan == pytest.approx(-math.atan(30 / 300))      # right of centre -> pan right
    assert d_tilt == pytest.approx(-math.atan(30 / 300))     # below centre -> tilt down


class FakeHeadNode:
    def __init__(self):
        self.sent = []

    def move_to_pose(self, pose, blocking=True):
        self.sent.append((dict(pose), blocking))

    def get_logger(self):
        return SimpleNamespace(error=lambda *a: None)


def test_follow_is_rate_limited_and_skips_tiny_changes(monkeypatch):
    node = FakeHeadNode()
    goals = iter([{'joint_head_pan': 0.0, 'joint_head_tilt': -0.8},
                  {'joint_head_pan': 0.005, 'joint_head_tilt': -0.8},     # too small a change
                  {'joint_head_pan': 0.2, 'joint_head_tilt': -0.8}])
    monkeypatch.setattr(head, 'head_goal', lambda n, p, f: next(goals))
    clock = iter([10.0, 10.05, 10.2, 10.4])
    monkeypatch.setattr(head.time, 'time', lambda: next(clock))
    assert head.follow(node, (1, 0, 0), 'base_link') is not None     # t=10.0: sent
    assert head.follow(node, (1, 0, 0), 'base_link') is None         # t=10.05: too soon
    assert head.follow(node, (1, 0, 0), 'base_link') is None         # t=10.2: tiny change
    assert head.follow(node, (1, 0, 0), 'base_link') is not None     # t=10.4: sent
    assert [blocking for _, blocking in node.sent] == [False, False]


def test_look_at_with_velocity_sends_tuples(monkeypatch):
    node = FakeHeadNode()
    monkeypatch.setattr(head, 'head_goal',
                        lambda n, p, f: {'joint_head_pan': 0.1, 'joint_head_tilt': -0.5})
    monkeypatch.setattr(head.time, 'sleep', lambda s: None)
    head.look_at(node, (1, 0, 0), 'base_link', velocity=1.0)
    assert node.sent == [({'joint_head_pan': (0.1, 1.0), 'joint_head_tilt': (-0.5, 1.0)}, True)]
