"""Tests for ball detection on synthetic camera images.

The fake camera is 1 m above the floor looking straight down, so a ball at
floor point (x, y) is at camera-frame (x, -y, 1 - r).

Needs the ROS environment (source ~/ament_ws/install/setup.bash).
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
cv_bridge = pytest.importorskip('cv_bridge')
detection = pytest.importorskip('mini_golf.perception.ball_detector')
from geometry_msgs.msg import TransformStamped  # noqa: E402

W, H = 424, 240
FX = FY = 300.0
CX, CY = 212.0, 120.0
CAM_HEIGHT = 1.0
R = detection.BALL_RADIUS
BRIDGE = cv_bridge.CvBridge()


class DownwardCameraTF:
    """Camera optical frame 1 m above the floor, looking straight down."""

    def lookup_transform(self, target, source, time, timeout=None):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = target, source
        t.transform.translation.z = CAM_HEIGHT
        t.transform.rotation.x, t.transform.rotation.w = 1.0, 0.0   # 180 deg about x
        return t


def frames(balls):
    """Colour + depth (uint16 mm) images with a white disk per (x, y, radius_px, depth_m)."""
    bgr = np.full((H, W, 3), 50, np.uint8)
    depth = np.zeros((H, W), np.uint16)
    for u, v, rad, z in balls:
        cv2.circle(bgr, (u, v), rad, (255, 255, 255), -1)
        cv2.circle(depth, (u, v), rad, int(z * 1000), -1)
    return bgr, depth


def ball_on_floor(x, y):
    """Pixel, radius and front-surface depth of a golf ball at floor point (x, y)."""
    z = CAM_HEIGHT - R
    return (int(round(FX * x / z + CX)), int(round(FY * -y / z + CY)),
            int(round(FX * R / z)), z - R)


def make_node(bgr, depth):
    logger = SimpleNamespace(info=lambda *a: None, warn=lambda *a: None,
                             error=lambda *a: None)
    color_msg = BRIDGE.cv2_to_imgmsg(bgr, 'bgr8')
    depth_msg = BRIDGE.cv2_to_imgmsg(depth, '16UC1')
    depth_msg.header.frame_id = 'camera_color_optical_frame'
    info = SimpleNamespace(k=[FX, 0.0, CX, 0.0, FY, CY, 0.0, 0.0, 1.0])
    return SimpleNamespace(latest_color=color_msg, latest_depth=depth_msg, depth_info=info,
                           tf2_buffer=DownwardCameraTF(), get_logger=lambda: logger)


def test_white_mask_finds_white_not_grey():
    bgr = np.full((50, 50, 3), 120, np.uint8)
    cv2.circle(bgr, (25, 25), 6, (250, 250, 250), -1)
    mask = detection.white_mask(bgr)
    assert mask[25, 25] == 255
    assert mask[2, 2] == 0


def test_blobs_biggest_first_and_elongated_rejected():
    bgr = np.full((H, W, 3), 50, np.uint8)
    cv2.circle(bgr, (100, 100), 5, (255, 255, 255), -1)
    cv2.circle(bgr, (300, 100), 9, (255, 255, 255), -1)
    cv2.rectangle(bgr, (50, 200), (250, 206), (255, 255, 255), -1)   # a white line
    blobs = detection._find_ball_blobs(make_node(bgr, np.zeros((H, W), np.uint16)), bgr)
    # (the mask's 2x2 opening can shift a centroid by a pixel)
    assert [(u, v) for u, v, _ in blobs] == [pytest.approx((300, 100), abs=1),
                                             pytest.approx((100, 100), abs=1)]


def test_find_ball_on_floor():
    bgr, depth = frames([ball_on_floor(0.3, 0.1)])
    x, y = detection.find_ball(make_node(bgr, depth))
    assert (x, y) == pytest.approx((0.3, 0.1), abs=0.01)


def test_find_ball_rejects_wrong_size_then_finds_ball():
    u, v, rad, z = ball_on_floor(-0.2, 0.15)
    bgr, depth = frames([(100, 60, rad * 4, z), (u, v, rad, z)])  # too big for its depth
    x, y = detection.find_ball(make_node(bgr, depth))
    assert (x, y) == pytest.approx((-0.2, 0.15), abs=0.01)


def test_find_ball_rejects_blob_off_the_floor():
    z = 0.5                                     # ball-sized, but 0.5 m above the floor
    bgr, depth = frames([(212, 120, int(round(FX * R / z)), z - R)])
    assert detection.find_ball(make_node(bgr, depth)) is None


def test_find_ball_no_white_blob():
    bgr, depth = frames([])
    assert detection.find_ball(make_node(bgr, depth)) is None


def test_find_ball_no_camera_data():
    node = make_node(*frames([]))
    node.latest_depth = None
    assert detection.find_ball(node) is None


def test_find_ball_no_depth_at_blob():
    u, v, rad, _ = ball_on_floor(0.3, 0.1)
    bgr, _ = frames([(u, v, rad, 1.0)])
    assert detection.find_ball(make_node(bgr, np.zeros((H, W), np.uint16))) is None


def test_hole_is_fixed():
    assert detection.find_hole(None) == detection.HOLE
    assert all(math.isfinite(c) for c in detection.HOLE)
