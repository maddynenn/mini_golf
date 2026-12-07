"""Tests for the robot-body mask (P2 follow-up after R1): the ball detector
ignores the robot's own arm, wrist, gripper, markers and club."""
import math
import threading
from types import SimpleNamespace

import numpy as np
import pytest

rb = pytest.importorskip('mini_golf.perception.robot_body')
club = pytest.importorskip('mini_golf.manipulation.club')

K = [305.0, 0.0, 211.5, 0.0, 305.0, 119.5, 0.0, 0.0, 1.0]
MODEL = club.ClubModel([(0.05, -0.009, -0.5823), (0.2, -0.0062, -0.7472), (0.45, -0.0138, -0.9866)])
SWING = {'joint_lift': 0.49, 'wrist_extension': 0.2, 'joint_wrist_yaw': 0.0}


def test_club_head_at_yaw_0_is_the_measured_point():
    x, y, z = rb.club_head(SWING, MODEL)
    assert (x, y) == pytest.approx(MODEL.head(0.2))
    assert z == rb.CLUB_HEAD_Z


def test_club_head_turns_about_the_wrist():
    wrist_y = -(rb.ARM_END_OUT_AT_NO_EXTENSION + 0.2)
    h0 = rb.club_head(SWING, MODEL)
    h1 = rb.club_head(dict(SWING, joint_wrist_yaw=1.0), MODEL)
    assert math.hypot(h1[0] - h0[0], h1[1] - wrist_y) == pytest.approx(wrist_y - h0[1])
    assert h1[0] > h0[0] + 0.2               # follow-through: the head swings forward (+x)


def test_capsules_skip_frames_tf_does_not_have():
    pts = {'link_lift': (-0.1, 0.13, 0.68), 'link_arm_l0': (-0.1, -0.34, 0.68)}
    caps = rb.capsules(pts)
    assert len(caps) == 1 and caps[0].radius == rb.ARM_RADIUS
    with_club = rb.capsules(dict(pts, link_grasp_center=(-0.02, -0.34, 0.43)), SWING, MODEL)
    assert len(with_club) == 3               # the arm, the club shaft and its head


def test_mask_covers_a_part_where_it_appears():
    # A sphere 1 m straight ahead of the camera (optical z): the image centre.
    cap = rb.Capsule((0.0, 0.0, 1.0), (0.0, 0.0, 1.0), 0.05)
    m = rb.body_mask([cap], np.eye(4), K, 1.0, 1.0, 424, 240, margin_px=0)
    assert m[120, 212] == 255
    r = 0.05 * 305.0 / 1.0                   # ~15 px
    assert m[120, int(212 + r - 2)] == 255 and m[120, int(212 + r + 3)] == 0
    behind = rb.Capsule((0.0, 0.0, -1.0), (0.0, 0.0, -1.0), 0.05)
    assert not rb.body_mask([behind], np.eye(4), K, 1.0, 1.0, 424, 240).any()


def test_mask_follows_the_depth_to_colour_scale():
    cap = rb.Capsule((0.2, 0.0, 1.0), (0.2, 0.0, 1.0), 0.02)
    m = rb.body_mask([cap], np.eye(4), K, 2.0, 2.0, 212, 120, margin_px=0)   # depth 2x colour
    u = (305.0 * 0.2 + 211.5) / 2.0
    assert m[60, int(round(u))] == 255


def test_in_base():
    assert rb.in_base(0.1, -0.1) and not rb.in_base(0.0, -0.75) and not rb.in_base(0.2, -0.75)
    assert rb.in_base(-0.32, 0.035)                   # R2's false ball, behind the base
    assert not rb.in_base(0.45, 0.0) and not rb.in_base(-0.6, 0.0)


# --- in the simulator: R1's false ball on the wrist label ---

def _sim_view(ball, joints, aim):
    """A stub node seeing the simulated picture (no ROS graph needed)."""
    pytest.importorskip('cv_bridge')
    from rclpy.clock import Clock
    from sensor_msgs.msg import CameraInfo, JointState
    from mini_golf.devtools.sim import robot_model as rm, sensors, world as wm
    from mini_golf.devtools.sim.fake_node import FakeHelloNode, FakeTF
    from mini_golf.perception import head

    pan, tilt = head.pan_tilt_for(aim, rm.HEAD_PAN_FIXED[:3, 3],
                                  (rm.HEAD_PAN_FIXED @ rm.HEAD_TILT_FIXED)[:3, 3])
    n = SimpleNamespace(world=wm.World(ball=ball, pin=None), lock=threading.Lock(),
                        joints=dict(rm.STOWED, **joints, joint_head_pan=pan, joint_head_tilt=tilt))
    clock = Clock()
    n.get_clock = lambda: clock
    n.get_logger = lambda: SimpleNamespace(info=lambda m: None, warn=lambda m: None,
                                           error=lambda m: None)
    n.tf2_buffer = FakeTF(n)
    cam = rm.head_frames(pan, tilt)['camera_color_optical_frame']
    bgr, depth = sensors.render_camera(n.world, cam, body=FakeHelloNode.body(n))
    stamp = clock.now().to_msg()
    from mini_golf.ros_utils import image_msg       # not cv_bridge: it fails on the robot (R3)
    n.latest_color, n.latest_depth = image_msg(bgr, 'bgr8'), image_msg(depth, '16UC1')
    for m in (n.latest_color, n.latest_depth):
        m.header.frame_id, m.header.stamp = 'camera_color_optical_frame', stamp
    n.depth_info = CameraInfo(width=rm.IMAGE_W, height=rm.IMAGE_H,
                              k=[rm.FX, 0.0, rm.CX, 0.0, rm.FY, rm.CY, 0.0, 0.0, 1.0])
    n.joint_state = JointState(name=list(n.joints), position=[float(v) for v in n.joints.values()])
    return n


FOLLOW_THROUGH = {'joint_lift': 0.49, 'wrist_extension': 0.2, 'joint_wrist_yaw': 1.0}


def test_sim_wrist_label_is_a_false_ball_without_the_mask_and_ignored_with_it():
    bd = pytest.importorskip('mini_golf.perception.ball_detector')
    n = _sim_view(None, FOLLOW_THROUGH, (0.3, -0.5, 0.0))
    false = bd.detect_ball(n, 'base_link', quiet=True, body=False)
    assert false is not None, 'the sim should reproduce R1: the label looks like a ball on the floor'
    assert bd.detect_ball(n, 'base_link', quiet=True) is None


def test_sim_real_ball_still_found_with_the_mask():
    bd = pytest.importorskip('mini_golf.perception.ball_detector')
    n = _sim_view((1.5, -0.4), FOLLOW_THROUGH, (1.0, -0.75, 0.02))
    d = bd.detect_ball(n, 'base_link', quiet=True)
    assert d is not None and (d.x, d.y) == pytest.approx((1.5, -0.4), abs=0.03)


def test_sim_ball_20_cm_in_front_of_the_club_is_not_masked():
    """measure_club.py and calibrate_swing.py place the ball there."""
    bd = pytest.importorskip('mini_golf.perception.ball_detector')
    hx, hy = club.club_head_at_impact(0.2)
    ball = (hx + 0.2, hy)
    n = _sim_view(ball, SWING, (ball[0], ball[1], 0.0))
    d = bd.detect_ball(n, 'base_link', quiet=True)
    assert d is not None and (d.x, d.y) == pytest.approx(ball, abs=0.03)
