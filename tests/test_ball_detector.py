"""Tests for ball detection on synthetic camera images.

The fake camera is 1 m above the floor looking straight down, so a ball at
floor point (x, y) is at camera-frame (x, -y, 1 - r).

Needs the ROS environment (source ~/ament_ws/install/setup.bash).
"""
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
from mini_golf.ros_utils import image_msg  # noqa: E402  (builds Image messages without cv_bridge)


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
    color_msg = image_msg(bgr, 'bgr8')          # not cv_bridge: it fails on the robot (R3)
    depth_msg = image_msg(depth, '16UC1')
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
    # body=False: no robot under this camera (the base check would take the ball for it)
    x, y = detection.find_ball(make_node(bgr, depth), body=False)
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


# --- P2: frame, region of interest, pin exclusion, repeated measurements ---

def test_detect_ball_reports_pixel_size_depth_and_frame():
    u, v, rad, z = ball_on_floor(0.3, 0.1)
    d = detection.detect_ball(make_node(*frames([(u, v, rad, z)])), frame='base_link')
    assert (d.x, d.y) == pytest.approx((0.3, 0.1), abs=0.01)
    assert d.z == pytest.approx(R, abs=0.01)
    assert (d.u, d.v) == pytest.approx((u, v), abs=1) and d.radius_px == pytest.approx(rad, rel=0.3)
    assert d.depth == pytest.approx(z, abs=0.005) and d.frame == 'base_link'


def test_roi_only_looks_inside_the_region():
    u, v, rad, z = ball_on_floor(0.3, 0.1)
    node = make_node(*frames([(u, v, rad, z)]))
    assert detection.detect_ball(node, roi=(u - 20, v - 20, u + 20, v + 20)) is not None
    assert detection.detect_ball(node, roi=(0, 0, 50, 50)) is None


def pin_and_ball_frames():
    """A ball on the floor right under the camera, and next to it (touching in the
    image, so the two white blobs merge) the top of a pin 0.3 m up."""
    ball = ball_on_floor(0.0, 0.0)                     # pixel (212, 120)
    pin_depth = CAM_HEIGHT - 0.30
    pin_u = ball[0] + 31                               # touches the ball's disk
    pin = (pin_u, ball[1], 25, pin_depth)              # ~6 cm radius at that depth
    pin_xy = ((pin_u - CX) * pin_depth / FX, 0.0)      # its axis on the floor (~7 cm away)
    return frames([pin, ball]), pin_xy


def test_ball_merged_with_the_pin_is_not_found_without_exclusion():
    (bgr, depth), _ = pin_and_ball_frames()
    assert detection.detect_ball(make_node(bgr, depth)) is None


def test_excluding_the_pin_finds_the_ball_touching_it():
    (bgr, depth), (px, py) = pin_and_ball_frames()
    shape = SimpleNamespace(height=0.381, base_diameter=0.052, diameter_at_ball_height=0.07,
                            max_diameter=0.121)
    pin = detection.pin_exclusion(px, py, shape)
    # body=False: this camera hangs over the ball with no robot under it (the
    # robot-body checks would put the ball under the base)
    d = detection.detect_ball(make_node(bgr, depth), exclude=[pin], body=False)
    assert d is not None and (d.x, d.y) == pytest.approx((0.0, 0.0), abs=0.01)


def test_remove_excluded_by_height_and_radius():
    # identity camera -> frame (shifted down), so pixel 3D points are easy to place.
    # Test pixels are 3 apart, so clearing a removed pixel's neighbours doesn't touch the others.
    info = SimpleNamespace(k=[1000.0, 0.0, 0.0, 0.0, 1000.0, 0.0, 0.0, 0.0, 1.0])
    mask = np.zeros((1, 16), np.uint8)
    mask[0, ::3] = 255                    # pixels 0, 3, 6, 9, 12, 15
    depth = np.zeros((1, 16), np.float32)
    cam_to_frame = np.eye(4)
    cam_to_frame[2, 3] = -0.9             # height = depth - 0.9
    # pixel u at depth z -> x = u * z / 1000, y = 0
    depth[0, 3] = 1.0                     # x 0.003, height 0.10 (high): within 0.1 -> removed
    depth[0, 6] = 0.92                    # x 0.006, height 0.02 (low): within 0.04 -> removed
    depth[0, 12] = 0.92                   # x 0.011, low: within 0.04 -> removed
    depth[0, 15] = 1.0                    # x 0.015, high: within 0.1 -> removed
    exclude = [detection.step_exclusion(0.0, 0.0, 0.04, 0.1)]
    out = detection._remove_excluded(mask, depth, info, 1.0, 1.0, cam_to_frame, exclude)
    assert [int(out[0, u]) for u in range(0, 16, 3)] == [255, 0, 0, 255, 0, 0]   # 0, 9: no depth


def test_remove_excluded_clears_slivers_next_to_the_object():
    info = SimpleNamespace(k=[1000.0, 0.0, 0.0, 0.0, 1000.0, 0.0, 0.0, 0.0, 1.0])
    mask = np.full((1, 3), 255, np.uint8)
    depth = np.zeros((1, 3), np.float32)
    cam_to_frame = np.eye(4)
    cam_to_frame[2, 3] = -0.9
    depth[0, 0] = 1.0                     # part of the object: removed
    # pixels 1 and 2 have no depth (kept by the 3D rule); 1 touches the removed
    # pixel in the image, so it is cleared too; 2 doesn't, so it stays
    exclude = [detection.Exclusion(0.0, 0.0, (0.0, 10.0), (0.0005, 0.0005))]
    out = detection._remove_excluded(mask, depth, info, 1.0, 1.0, cam_to_frame, exclude)
    assert out[0].tolist() == [0, 0, 255]


def test_remove_excluded_keeps_low_pixels_outside_the_base():
    info = SimpleNamespace(k=[100.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0, 0.0, 1.0])
    mask = np.full((1, 1), 255, np.uint8)
    depth = np.zeros((1, 1), np.float32)
    cam_to_frame = np.eye(4)
    cam_to_frame[0, 3] = 0.06                          # the point is 6 cm from the axis
    cam_to_frame[2, 3] = -0.9
    depth[0, 0] = 0.92                                 # height 0.02: low (ball height)
    exclude = [detection.step_exclusion(0.0, 0.0, 0.04, 0.1)]
    assert detection._remove_excluded(mask, depth, info, 1.0, 1.0, cam_to_frame, exclude)[0, 0] == 255


def test_measure_ball_median_and_spread(monkeypatch):
    readings = iter([(1.00, 2.00), None, (1.02, 2.00), (0.99, 2.01), (1.01, 1.99)])
    monkeypatch.setattr(detection, 'wait_for_fresh_frames', lambda node, timeout: True)

    def fake_detect(node, frame, roi, exclude, quiet, **kw):
        r = next(readings)
        return None if r is None else detection.Detection(r[0], r[1], R, 0, 0, 1.0, 1.0, frame)

    monkeypatch.setattr(detection, 'detect_ball', fake_detect)
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=lambda *a: None,
                                                               warn=lambda *a: None))
    m = detection.measure_ball(node, frame='base_link', n=5)
    assert (m.x, m.y) == pytest.approx((1.005, 2.0)) and m.count == 4
    assert m.spread == pytest.approx(np.hypot(0.015, 0.01), abs=1e-6)   # (0.99, 2.01)


def test_measure_ball_too_few_sightings(monkeypatch):
    monkeypatch.setattr(detection, 'wait_for_fresh_frames', lambda node, timeout: True)
    monkeypatch.setattr(detection, 'detect_ball', lambda *a, **k: None)
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=lambda *a: None,
                                                               warn=lambda *a: None))
    assert detection.measure_ball(node, n=3) is None


def test_pin_exclusion_follows_the_profile():
    shape = SimpleNamespace(height=0.381, base_diameter=0.052, diameter_at_ball_height=0.07,
                            max_diameter=0.121)
    e = detection.pin_exclusion(0.0, 0.0, shape)
    r = lambda z: float(np.interp(z, e.heights, e.radii))   # noqa: E731
    assert r(0.0) == pytest.approx(0.031) and r(R) == pytest.approx(0.04)
    assert r(0.05) > 0.045            # the pin is already wider 5 cm up
    assert r(0.3) == pytest.approx(0.0655)


def test_image_msg_round_trips_through_cv_bridge():
    """ros_utils.image_msg (used instead of cv_bridge's cv2_to_imgmsg, which fails
    on the robot) gives messages the robot's code (imgmsg_to_cv2) reads back."""
    rng = np.random.default_rng(0)
    bgr = rng.integers(0, 255, (H, W, 3), dtype=np.uint8)
    depth = rng.integers(0, 5000, (H, W), dtype=np.uint16)
    b = cv_bridge.CvBridge()
    assert np.array_equal(b.imgmsg_to_cv2(image_msg(bgr, 'bgr8'), desired_encoding='bgr8'), bgr)
    assert np.array_equal(b.imgmsg_to_cv2(image_msg(depth, '16UC1'), desired_encoding='passthrough'), depth)


def test_setup_waits_for_the_aligned_depth_to_be_discovered():
    """R4: the topics were listed before ROS discovery found them, so a third of
    the runs used the unaligned depth (positions 10-40 cm off)."""
    from types import SimpleNamespace
    calls = []

    def topics():
        calls.append(1)
        found = [detection.COLOR_TOPIC, detection.ALIGNED_DEPTH_TOPIC] if len(calls) > 2 else []
        return [(t, ['sensor_msgs/msg/Image']) for t in found]
    node = SimpleNamespace(get_topic_names_and_types=topics)
    assert detection.ALIGNED_DEPTH_TOPIC in detection._camera_topics(node, timeout=5.0, poll=0.01)
    assert len(calls) == 3
    gone = SimpleNamespace(get_topic_names_and_types=lambda: [])
    assert detection._camera_topics(gone, timeout=0.05, poll=0.01) == []
