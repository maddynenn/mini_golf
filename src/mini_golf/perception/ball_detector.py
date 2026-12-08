"""Ball detection: find the white golf ball with the robot's head camera.

    setup(node)              subscribe to the camera, tilt the head down
    find_ball(node)          ball (x, y) in FLOOR_FRAME from the latest frames, or None
    detect_ball(node, frame=, roi=, exclude=, quiet=, body=)
                             the same as a Detection (position, pixel, size, depth),
                             in any frame (e.g. base_link), optionally only inside a
                             region of the image and ignoring the pin's pixels; the
                             robot's own body is ignored (perception/robot_body.py)
    measure_ball(node, frame, n)   median and spread over n fresh frames (still ball)
    project(node, point, frame)    the colour-image pixel where a 3D point appears
    pin_exclusion(x, y, shape)     an Exclusion for the target, for exclude=
    save_debug_images(node)  write the current frame, white mask and robot-body mask
                             to output/debug/
    upright_picture(node)    the current frame turned upright (for logs)

Uses the head D435i camera (same topic names in sim and on the real robot):
    RGB:        /camera/color/image_raw        (bgr8)
    depth:      /camera/depth/image_rect_raw   (32FC1 metres in sim, 16UC1 mm real)
    depth info: /camera/depth/camera_info      (intrinsics for deprojection)

find_ball() isolates the small *white* golf ball (standard 42.67 mm diameter) by
colour (HSV: low saturation, high brightness) + shape, gets its pixel,
reads the depth there, deprojects to a 3D point in the camera frame (pushed back
by one ball radius so it is the ball's centre, not its front surface), and
transforms it into FLOOR_FRAME -- the same frame get_robot_floor_pose_xya()
returns -- so game/shot.py can line up beside it.

White is a weak cue on its own (walls, paper, tape, glare are white too), so each
candidate blob must also (1) have an apparent size that matches a 42.67 mm ball
at the measured depth, and (2) sit on the floor. Works best on a dark/coloured
floor or carpet.

Test it on its own with scripts/run_detection.py. The target (the pin) is not
detected yet: its position is set in config/course.yaml.
"""
import math
import os
import time
from collections import namedtuple

import numpy as np
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
from tf2_geometry_msgs import do_transform_point

from mini_golf import paths
from mini_golf.perception import robot_body

# --- Frames / topics ---
# The ball is reported in the map frame, the same frame Nav2 goals use
# (navigation/goal.py), so its (x, y) can be sent straight to go_to().
# Needs the navigation launch running (AMCL publishes map -> odom).
# In test mode (course.yaml use_map: false) play.py and run_line_up.py set this
# to 'odom'; run_detection.py and run_scan.py always use 'map'.
FLOOR_FRAME = 'map'
COLOR_TOPIC = '/camera/color/image_raw'
DEPTH_TOPIC = '/camera/depth/image_rect_raw'
DEPTH_INFO_TOPIC = '/camera/depth/camera_info'
# On the real robot the depth and colour sensors are offset with different
# fields of view, so a colour pixel doesn't line up with the raw depth image.
# realsense publishes depth re-projected onto the colour image; when that topic
# exists we use it (with the colour intrinsics) instead.
ALIGNED_DEPTH_TOPIC = '/camera/aligned_depth_to_color/image_raw'
ALIGNED_DEPTH_INFO_TOPIC = '/camera/color/camera_info'

# --- Head pose used to look at the floor ahead of the robot ---
HEAD_TILT = -0.8            # rad, look down at the floor ahead
HEAD_PAN = 0.0             # rad, look forward (+x)

# --- White-ball thresholds (HSV; OpenCV S and V are 0-255) ---
# White = low saturation, high brightness; hue is meaningless so it spans 0-179.
# The shadowed underside of the ball is greyer, so V isn't set too high; the
# size and floor-height checks in find_ball reject other white things.
# Measured on the real robot: the ball is S <= ~8, V ~210-255; chairs, floor
# glare and other clutter sit at S 20-60, V 160-200. (Was V >= 160, S <= 60,
# which let a lot of that clutter through.)
WHITE_LOWER = (0, 0, 200)      # (H, S, V) lower bound -- lower V if the ball looks grey
WHITE_UPPER = (179, 30, 255)   # (H, S, V) upper bound -- raise S if the ball looks tinted
BALL_RADIUS = 0.021335     # m, standard golf ball: 1.68 in / 42.67 mm diameter
                           # (depth sees the front face; we add this along the
                           # camera ray to get the centre)
MIN_BALL_AREA = 6          # px^2, ignore specks (a golf ball ~3 m away is only ~10-20 px^2)
MAX_BALL_AREA = 20000      # px^2, ignore huge regions (walls, paper)
MIN_CIRCULARITY = 0.5      # 4*pi*area / perimeter^2 (1.0 = perfect circle).
CIRCULARITY_MIN_AREA = 60  # px^2, below this the contour is too pixelated to judge roundness
MAX_CANDIDATES = 10        # try this many blobs (biggest first) before giving up
# Apparent size check: expected radius in pixels is fx * BALL_RADIUS / depth.
# Measured/expected must be within this range (loose, because the mask can miss
# the shadowed half or include a bit of glare around the ball).
SIZE_RATIO_MIN = 0.4
SIZE_RATIO_MAX = 2.0
# Ball centre height above the floor must be in this range, or the blob is
# rejected (something white on a table/wall, or a bad depth reading). Expected
# value is BALL_RADIUS (~0.021 m); FLOOR_FRAME's z = 0 is the floor.
MIN_BALL_HEIGHT = -0.08    # m
MAX_BALL_HEIGHT = 0.12     # m
DEPTH_PATCH = 5            # NxN patch for a robust (median) depth reading
# Ignore the robot's own arm, wrist, gripper, markers and club in the image, and
# detections under the base (perception/robot_body.py). R1: a white square on
# the wrist was taken for the ball.
ROBOT_BODY_MASK = True
BODY_TF_TIMEOUT = 0.05     # s per arm-frame lookup; frames TF doesn't have are then skipped

_bridge = CvBridge()


DISCOVERY_TIMEOUT = 10.0    # s to wait for the camera's topics to be discovered


def _camera_topics(node, timeout=DISCOVERY_TIMEOUT, poll=0.2):
    """The topic names once the colour and aligned-depth topics are discovered,
    or whatever is known after timeout. R4: asked right after the node started,
    ROS discovery hadn't found them yet, so a third of the runs used the
    unaligned depth image (positions 10-40 cm off) though the camera was fine."""
    end = time.time() + timeout
    while True:
        topics = [name for name, _ in node.get_topic_names_and_types()]
        if (COLOR_TOPIC in topics and ALIGNED_DEPTH_TOPIC in topics) or time.time() >= end:
            return topics
        time.sleep(poll)


def setup(node, tilt_head=True):
    """Subscribe to the head camera and tilt the head down to see the floor.
    tilt_head=False leaves the head where it is (e.g. after run_look_at.py)."""
    node.latest_color = None
    node.latest_depth = None
    node.depth_info = None

    depth_topic, info_topic = DEPTH_TOPIC, DEPTH_INFO_TOPIC
    topics = _camera_topics(node)
    if ALIGNED_DEPTH_TOPIC in topics:
        depth_topic, info_topic = ALIGNED_DEPTH_TOPIC, ALIGNED_DEPTH_INFO_TOPIC
    if COLOR_TOPIC not in topics:
        node.get_logger().error(
            f'detection: {COLOR_TOPIC} is not published. On the real robot start the '
            'camera: ros2 launch stretch_core d435i_low_resolution.launch.py')
    elif depth_topic != ALIGNED_DEPTH_TOPIC:
        node.get_logger().error(
            f'detection: {ALIGNED_DEPTH_TOPIC} is not published, so depth comes from {DEPTH_TOPIC}, '
            'which is not aligned with the colour image: ball positions will be 10-40 cm off. '
            'Restart the camera launch (d435i_low_resolution.launch.py) and this script')
    node.get_logger().info(f'detection: depth from {depth_topic}')

    # The sim (and real) camera topics publish BEST_EFFORT, so subscribe with
    # sensor-data QoS or the callbacks never fire (QoS-incompatible otherwise).
    node.create_subscription(Image, COLOR_TOPIC,
                             lambda m: _set(node, 'latest_color', m), qos_profile_sensor_data)
    node.create_subscription(Image, depth_topic,
                             lambda m: _set(node, 'latest_depth', m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, info_topic,
                             lambda m: _set(node, 'depth_info', m), qos_profile_sensor_data)

    # Head move_to_pose is only honored in position mode (the sim often starts in
    # navigation mode), so switch first or the head won't actually tilt down.
    node.switch_to_position_mode()
    time.sleep(1.0)

    # Point the head down-and-forward so the ball is in view, then let frames arrive.
    if tilt_head:
        node.move_to_pose({'joint_head_pan': HEAD_PAN, 'joint_head_tilt': HEAD_TILT}, blocking=True)
        time.sleep(2.0)
        node.get_logger().info('detection: head tilted down, waiting for camera frames')
    else:
        node.get_logger().info('detection: head left where it is, waiting for camera frames')
    _wait_for_frames(node, timeout=10.0)


Detection = namedtuple('Detection', 'x y z u v radius_px depth frame')
# x, y, z: the ball's centre in `frame` (m). u, v: its pixel in the raw colour
# image, radius_px its radius there (for a region of interest when tracking).
# depth: camera to the ball's front surface (m).

Exclusion = namedtuple('Exclusion', 'x y heights radii')
# An upright object (the pin) whose white pixels must not count as ball, at
# (x, y) in the detection frame. A white pixel at height z is removed if it is
# within the object's radius at that height of its axis: radius = interpolated
# from the profile (heights, radii; increasing heights, m). Following the real
# profile matters near the floor: a pin widens quickly above its base, and a
# ball touching it should keep nearly all its pixels.
EXCLUDE_MARGIN = 0.005                          # m added to the object's radius...
EXCLUDE_PIXEL_MARGIN = 1.5                      # ...plus this many pixel widths at its range:
                                                # edge pixels take their depth from slightly off
                                                # the object, so they land up to ~1 px outside it
PIN_WIDEST_HEIGHT = 0.114                       # m, a bowling pin is widest 4.5 in up


def pin_exclusion(x, y, shape):
    """Exclusion for a target shape (e.g. game.course.TARGET_SHAPE: base_diameter,
    diameter_at_ball_height, max_diameter, height) standing at (x, y). Its
    profile: the base at the floor, the ball-height diameter at the ball's
    centre height, the widest at PIN_WIDEST_HEIGHT and above (the head narrows,
    but nothing that high is ball-sized and on the floor anyway)."""
    m = EXCLUDE_MARGIN
    heights = (0.0, BALL_RADIUS, PIN_WIDEST_HEIGHT, max(shape.height, PIN_WIDEST_HEIGHT) + 0.1)
    radii = (shape.base_diameter / 2 + m, shape.diameter_at_ball_height / 2 + m,
             shape.max_diameter / 2 + m, shape.max_diameter / 2 + m)
    return Exclusion(x, y, heights, radii)


def step_exclusion(x, y, low_radius, high_radius, split=2 * BALL_RADIUS + 0.01):
    """An Exclusion that is low_radius up to split (m) high and high_radius above
    (for simple shapes and tests)."""
    return Exclusion(x, y, (0.0, split, split + 1e-6, 10.0),
                     (low_radius, low_radius, high_radius, high_radius))


def find_ball(node, frame=None, roi=None, exclude=(), quiet=False, body=ROBOT_BODY_MASK):
    """Return the white golf ball's (x, y) in frame (default FLOOR_FRAME), or None
    if not seen. See detect_ball() for the options."""
    d = detect_ball(node, frame, roi, exclude, quiet, body)
    return None if d is None else (d.x, d.y)


def detect_ball(node, frame=None, roi=None, exclude=(), quiet=False, body=ROBOT_BODY_MASK,
                near=None, near_radius=None):
    """The best golf-ball candidate in the latest frames, as a Detection, or None.
    Without near: the first candidate that passes every check (biggest blob first).
    near: (x, y) in frame where the ball should be: the candidate nearest it,
    and only within near_radius (m) if given. See detect_balls() for the rest.
    """
    if near is None:
        found = detect_balls(node, frame, roi, exclude, quiet, body, limit=1)
        return found[0] if found else None
    found = detect_balls(node, frame, roi, exclude, quiet, body)
    if not found:
        return None
    best = min(found, key=lambda d: math.hypot(d.x - near[0], d.y - near[1]))
    if near_radius is not None and math.hypot(best.x - near[0], best.y - near[1]) > near_radius:
        return None
    return best


def detect_balls(node, frame=None, roi=None, exclude=(), quiet=False, body=ROBOT_BODY_MASK,
                 limit=None):
    """Every golf-ball candidate in the latest frames that passes the checks
    (biggest blob first, at most MAX_CANDIDATES blobs looked at, or limit found),
    as Detections. Several means several ball-like things are in view.

    frame: frame to report in (default FLOOR_FRAME); its z = 0 must be the floor
        (map, odom and base_link all are).
    roi: (u0, v0, u1, v1) in raw colour-image pixels: only look inside it.
    exclude: Exclusion()s (e.g. the pin) whose white pixels aren't ball.
    quiet: don't log every rejected blob (for running on every frame).
    body: ignore the robot's own body (robot_body_mask()) and detections under
        the base.
    """
    frame = FLOOR_FRAME if frame is None else frame
    info_log = (lambda *a: None) if quiet else node.get_logger().info
    color_msg = node.latest_color
    depth_msg = node.latest_depth
    info = node.depth_info
    if color_msg is None or depth_msg is None or info is None:
        node.get_logger().warn('find_ball: no camera data yet')
        return []

    bgr = _bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
    depth = _bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
    camera_frame = depth_msg.header.frame_id

    # Lots of things are white, so several blobs may match. Try them biggest
    # first and keep the first one that has valid depth, is golf-ball sized at
    # that depth, and sits on the floor.
    sx = depth.shape[1] / bgr.shape[1]
    sy = depth.shape[0] / bgr.shape[0]
    mask = white_mask(bgr)
    if roi is not None:
        mask = _crop_mask(mask, roi)
    if exclude:
        tf = lookup(node, frame, camera_frame, depth_msg.header.stamp)
        if tf is None:
            return []
        mask = _remove_excluded(mask, depth, info, sx, sy, transform_matrix(tf), exclude)
    if body:
        body_px = robot_body_mask(node, camera_frame, depth_msg.header.stamp, info, sx, sy,
                                  mask.shape[1], mask.shape[0])
        if body_px is not None:
            mask[body_px > 0] = 0
    found = []
    for u, v, radius_px in _find_ball_blobs(node, bgr, mask, quiet):
        # The blob pixel is in the colour image; sample depth at the matching
        # pixel (scaled in case depth and colour differ in resolution). Shrink
        # the patch for small (far) blobs so it doesn't read the floor behind.
        du, dv = int(round(u * sx)), int(round(v * sy))
        r = max(1, min(DEPTH_PATCH // 2, int(radius_px * sx / 2)))
        z = _depth_at(depth, du, dv, r)
        if z is None:
            info_log(f'find_ball: blob at ({u}, {v}) has no valid depth, skipping')
            continue

        # A golf ball at depth z should look about fx * R / z pixels in radius.
        expected_px = info.k[0] * BALL_RADIUS / z
        ratio = (radius_px * sx) / expected_px if expected_px > 0 else 0.0
        if not SIZE_RATIO_MIN <= ratio <= SIZE_RATIO_MAX:
            info_log(f'find_ball: blob at ({u}, {v}) is {ratio:.1f}x golf-ball size at '
                     f'{z:.2f} m, skipping')
            continue

        point_cam = _deproject(info, du, dv, z)
        point_cam = _surface_to_center(point_cam, BALL_RADIUS)   # front face -> ball centre
        point_floor = _to_floor_frame(node, point_cam, camera_frame, frame, depth_msg.header.stamp)
        if point_floor is None:
            return found                         # TF is broken; other blobs won't help

        height = point_floor[2]
        if not MIN_BALL_HEIGHT <= height <= MAX_BALL_HEIGHT:
            info_log(f'find_ball: blob at ({u}, {v}) is {height:.2f} m above the floor, not a ball')
            continue
        if body:
            in_base = point_floor if frame == 'base_link' else _to_floor_frame(
                node, point_cam, camera_frame, 'base_link', depth_msg.header.stamp)
            if in_base is not None and robot_body.in_base(in_base[0], in_base[1]):
                info_log(f'find_ball: blob at ({u}, {v}) is under the robot, not a ball')
                continue

        info_log(f'find_ball: ball at ({point_floor[0]:.2f}, {point_floor[1]:.2f}) in {frame}')
        found.append(Detection(point_floor[0], point_floor[1], point_floor[2], u, v, radius_px, z, frame))
        if limit is not None and len(found) >= limit:
            break
    return found


def robot_body_mask(node, camera_frame, stamp, info, sx, sy, width, height):
    """uint8 mask (colour-image size, 255 = robot) of the pixels showing the
    robot's arm, wrist, gripper, markers and club, for the image taken at stamp;
    None if the joints or TF aren't known. The arm frames come from TF (the
    latest: the arm is still while the camera looks for the ball); frames TF
    doesn't have are skipped (and not asked for again)."""
    from mini_golf.manipulation import arm
    joints = arm.joint_positions(node)
    if joints is None:
        return None
    try:
        cam_from_base = transform_matrix(_lookup_at(node, camera_frame, 'base_link', stamp))
    except Exception:
        return None
    missing = node.__dict__.setdefault('body_frames_missing', set())
    points = {}
    for f in robot_body.FRAMES:
        if f in missing:
            continue
        try:
            tf = node.tf2_buffer.lookup_transform('base_link', f, Time(),
                                                  timeout=Duration(seconds=BODY_TF_TIMEOUT))
        except Exception:
            missing.add(f)
            node.get_logger().warn(f'find_ball: no TF for {f}; the robot-body mask leaves it out')
            continue
        tr = tf.transform.translation
        points[f] = (tr.x, tr.y, tr.z)
    caps = robot_body.capsules(points, joints)
    return robot_body.body_mask(caps, cam_from_base, info.k, sx, sy, width, height)


def project(node, point, frame):
    """Raw colour-image pixel (u, v) where point ((x, y, z) in frame) appears, or
    None if it is behind the camera or there is no camera data / TF."""
    depth_msg, info, color = node.latest_depth, node.depth_info, node.latest_color
    if depth_msg is None or info is None or color is None:
        return None
    tf = lookup(node, depth_msg.header.frame_id, frame)
    if tf is None:
        return None
    x, y, z = (transform_matrix(tf) @ np.array([point[0], point[1], point[2], 1.0]))[:3]
    if z <= 0.05:
        return None
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    du, dv = fx * x / z + cx, fy * y / z + cy                  # depth-image pixel
    sx = depth_msg.width / color.width if color.width else 1.0
    sy = depth_msg.height / color.height if color.height else 1.0
    return (du / sx, dv / sy)


HIDDEN_FRACTION = 0.25      # hidden_by_body: this much of the ball's disc under the mask
                            # (the mask's margin clips a ball at its edge, and a clipped
                            # blob fails the size and roundness checks)


def hidden_by_body(node, point, frame):
    """True if a ball at point ((x, y) on the floor, in frame) would be hidden by
    the robot-body mask in the latest frame: at least HIDDEN_FRACTION of the
    ball's disc in the picture is masked. False if it isn't, or if there is no
    camera data, TF or mask to tell (or the point is out of the picture)."""
    depth_msg, info, color = node.latest_depth, node.depth_info, node.latest_color
    if depth_msg is None or info is None or color is None:
        return False
    tf = lookup(node, depth_msg.header.frame_id, frame)
    if tf is None:
        return False
    x, y, z = (transform_matrix(tf) @ np.array([point[0], point[1], BALL_RADIUS, 1.0]))[:3]
    if z <= 0.05:
        return False
    sx = depth_msg.width / color.width if color.width else 1.0
    sy = depth_msg.height / color.height if color.height else 1.0
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    u, v = (fx * x / z + cx) / sx, (fy * y / z + cy) / sy       # colour-image pixel
    w, h = color.width, color.height
    if not (0 <= u < w and 0 <= v < h):
        return False
    mask = robot_body_mask(node, depth_msg.header.frame_id, depth_msg.header.stamp, info, sx, sy, w, h)
    if mask is None:
        return False
    r = max(1.0, fx * BALL_RADIUS / z / sx)                      # ball radius, colour pixels
    disc = np.zeros_like(mask)
    cv2.circle(disc, (int(round(u)), int(round(v))), int(math.ceil(r)), 255, -1)
    inside = disc > 0
    return float(np.count_nonzero(mask[inside] > 0)) / max(1, np.count_nonzero(inside)) >= HIDDEN_FRACTION


BallMeasurement = namedtuple('BallMeasurement', 'x y spread count')
# x, y: median of the detections (m). spread: the largest distance of any
# detection from the median (m). count: how many frames saw the ball.
MEASURE_FRAME_TIMEOUT = 3.0     # s to wait for each fresh frame


def measure_ball(node, frame=None, n=5, min_count=None, exclude=(), roi=None, near=None,
                 near_radius=None):
    """Detect the ball on n fresh frames and return a BallMeasurement (median
    position and spread), or None if it was seen on fewer than min_count of
    them (default: more than half). For precise, still-ball positions.
    near, near_radius: as detect_ball() (the candidate nearest where it should be)."""
    min_count = n // 2 + 1 if min_count is None else min_count
    points = []
    for _ in range(n):
        if not wait_for_fresh_frames(node, MEASURE_FRAME_TIMEOUT):
            node.get_logger().warn('measure_ball: no fresh camera frame')
            continue
        d = detect_ball(node, frame, roi, exclude, quiet=True, near=near, near_radius=near_radius)
        if d is not None:
            points.append((d.x, d.y))
    if len(points) < min_count:
        node.get_logger().info(f'measure_ball: ball seen on {len(points)} of {n} frames')
        return None
    return summarise(points)


CLUSTER_DIST = 0.10          # m: candidates closer than this on different frames are one thing


def ball_candidates(node, frame=None, n=5, exclude=(), min_count=None):
    """The ball-like things in view: every candidate on n fresh frames, grouped
    into places (within CLUSTER_DIST). [(x, y, count)], most often seen first;
    only places seen on at least min_count frames (default: more than half)."""
    min_count = n // 2 + 1 if min_count is None else min_count
    groups = []                                   # [[sum_x, sum_y, count]]
    for _ in range(n):
        if not wait_for_fresh_frames(node, MEASURE_FRAME_TIMEOUT):
            continue
        for d in detect_balls(node, frame, None, exclude, quiet=True):
            for g in groups:
                if math.hypot(g[0] / g[2] - d.x, g[1] / g[2] - d.y) < CLUSTER_DIST:
                    g[0] += d.x
                    g[1] += d.y
                    g[2] += 1
                    break
            else:
                groups.append([d.x, d.y, 1])
    out = [(g[0] / g[2], g[1] / g[2], g[2]) for g in groups if g[2] >= min_count]
    return sorted(out, key=lambda c: -c[2])


def sole_ball(node, frame=None, n=5, exclude=()):
    """(the ball (x, y) in frame, or None; every candidate place) when the ball
    isn't where it was expected (R3): the one ball-like thing in view over n
    frames (ball_candidates), anywhere in the picture. None if there is none, or
    several (then which is the ball is not guessed)."""
    cands = ball_candidates(node, frame, n=n, exclude=exclude)
    return ((cands[0][0], cands[0][1]) if len(cands) == 1 else None), cands


def summarise(points):
    """BallMeasurement of a list of (x, y): median and largest distance from it."""
    xs, ys = np.array([p[0] for p in points]), np.array([p[1] for p in points])
    mx, my = float(np.median(xs)), float(np.median(ys))
    spread = float(np.max(np.hypot(xs - mx, ys - my)))
    return BallMeasurement(mx, my, spread, len(points))


def wait_for_fresh_frames(node, timeout):
    """Drop the frames we have and wait for new colour and depth ones. True if they came."""
    node.latest_color = None
    node.latest_depth = None
    start = time.time()
    while time.time() - start < timeout:
        if node.latest_color is not None and node.latest_depth is not None:
            return True
        time.sleep(0.02)
    return False


def upright_picture(node):
    """The latest colour frame turned upright (BGR), or None. The head camera is
    mounted on its side, so raw frames are turned 90 deg counterclockwise."""
    if node.latest_color is None:
        return None
    bgr = _bridge.imgmsg_to_cv2(node.latest_color, desired_encoding='bgr8')
    return cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)


MARK_COLOURS = {'ball': (0, 200, 0), 'candidate': (0, 0, 255), 'expected': (0, 220, 255),
                'pin': (255, 120, 0)}


def annotated_picture(node, marks, frame, body=True):
    """The latest colour frame turned upright (BGR) with marks drawn on it, or
    None. marks: [(kind, (x, y), label)] in frame, kind one of MARK_COLOURS
    ('ball' = chosen, green circle; 'candidate' = other ball-like things, red;
    'expected' = where the ball should be, yellow cross; 'pin', blue). The
    robot-body mask is tinted red when body. For game logs (run_approach.py)."""
    if node.latest_color is None:
        return None
    raw = _bridge.imgmsg_to_cv2(node.latest_color, desired_encoding='bgr8').copy()
    h = raw.shape[0]
    if body and node.latest_depth is not None and node.depth_info is not None:
        dm = node.latest_depth
        mask = robot_body_mask(node, dm.header.frame_id, dm.header.stamp, node.depth_info,
                               dm.width / raw.shape[1], dm.height / raw.shape[0], raw.shape[1], h)
        if mask is not None:
            raw[mask > 0] = (0.5 * raw[mask > 0] + (0, 0, 127)).astype(np.uint8)
    up = cv2.rotate(raw, cv2.ROTATE_90_CLOCKWISE)
    for kind, xy, label in marks:
        uv = project(node, (xy[0], xy[1], BALL_RADIUS), frame)
        if uv is None:
            continue
        p = (int(round(h - 1 - uv[1])), int(round(uv[0])))        # raw (u, v) -> upright (x, y)
        c = MARK_COLOURS.get(kind, (255, 255, 255))
        if kind == 'expected':
            cv2.drawMarker(up, p, c, cv2.MARKER_CROSS, 14, 2)
        else:
            cv2.circle(up, p, 9 if kind == 'ball' else 7, c, 2)
        if label:
            cv2.putText(up, label, (p[0] + 8, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.35, c, 1)
    return up


def save_debug_images(node):
    """Save what the head camera sees now, and its white mask, to output/debug/."""
    if node.latest_color is None:
        node.get_logger().error('No color frame to save. Is the camera running? '
                                '(ros2 launch stretch_core d435i_low_resolution.launch.py)')
        return
    bgr = _bridge.imgmsg_to_cv2(node.latest_color, desired_encoding='bgr8')
    os.makedirs(paths.DEBUG_DIR, exist_ok=True)
    # The head camera is mounted on its side, so raw frames come out turned 90 deg
    # counterclockwise. Turn the saved pictures upright (detection uses the raw frame).
    upright = cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)
    cv2.imwrite(os.path.join(paths.DEBUG_DIR, 'debug_color.png'), upright)
    cv2.imwrite(os.path.join(paths.DEBUG_DIR, 'debug_mask.png'), white_mask(upright))
    saved = 'debug_color.png and debug_mask.png'
    depth_msg, info = node.latest_depth, node.depth_info
    if depth_msg is not None and info is not None:
        sx, sy = depth_msg.width / bgr.shape[1], depth_msg.height / bgr.shape[0]
        body = robot_body_mask(node, depth_msg.header.frame_id, depth_msg.header.stamp, info,
                               sx, sy, bgr.shape[1], bgr.shape[0])
        if body is not None:
            # The robot-body mask over the picture (tinted red): check it covers the arm,
            # wrist, gripper and club, and nothing else.
            tinted = bgr.copy()
            tinted[body > 0] = (0.5 * tinted[body > 0] + (0, 0, 127)).astype(np.uint8)
            cv2.imwrite(os.path.join(paths.DEBUG_DIR, 'debug_body.png'),
                        cv2.rotate(tinted, cv2.ROTATE_90_CLOCKWISE))
            saved += ' and debug_body.png'
    node.get_logger().info(f'Saved {saved} to {paths.DEBUG_DIR}')


# --- helpers ---------------------------------------------------------------

def _set(node, attr, msg):
    setattr(node, attr, msg)


def _wait_for_frames(node, timeout):
    start = time.time()
    while time.time() - start < timeout:
        if node.latest_color is not None and node.latest_depth is not None \
                and node.depth_info is not None:
            return
        time.sleep(0.1)
    node.get_logger().warn('detection: timed out waiting for camera frames '
                           '(real robot: is d435i_low_resolution.launch.py running? '
                           'sim: launched with use_cameras:=true?)')


def _find_ball_blobs(node, bgr, mask=None, quiet=False):
    """Roughly circular white blobs -> [(u, v, radius_px), ...], biggest first.
    mask: the white mask to use (default white_mask(bgr))."""
    if mask is None:
        mask = white_mask(bgr)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blobs = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_BALL_AREA or area > MAX_BALL_AREA:
            continue
        perimeter = cv2.arcLength(c, True)
        if perimeter == 0:
            continue
        circularity = 4.0 * np.pi * area / (perimeter * perimeter)
        if area >= CIRCULARITY_MIN_AREA and circularity < MIN_CIRCULARITY:
            continue
        m = cv2.moments(c)
        if m['m00'] == 0:
            continue
        u = int(m['m10'] / m['m00'])
        v = int(m['m01'] / m['m00'])
        blobs.append((area, u, v, float(np.sqrt(area / np.pi))))

    if not blobs:
        if not quiet:
            node.get_logger().warn('find_ball: no white circular blob found')
        return []

    blobs.sort(reverse=True)
    return [(u, v, rad) for _, u, v, rad in blobs[:MAX_CANDIDATES]]


def white_mask(bgr):
    """Binary mask of white-ish pixels (also saved by save_debug_images)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, WHITE_LOWER, WHITE_UPPER)
    # Small kernels: a golf ball can be only a few pixels across, and a big
    # close would merge it with nearby white clutter.
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    return mask


# At least this fraction of the depth patch must be valid. Parts of the robot
# itself (gripper, club, labels) are often closer than the D435i's ~0.3 m minimum
# range, so they have no depth: the few valid pixels around them are the floor
# behind, which made a white robot part look like a ball on the floor.
MIN_VALID_DEPTH_FRACTION = 0.5


def _depth_at(depth, u, v, r=DEPTH_PATCH // 2):
    """Median depth (metres) over a (2r+1)^2 patch at (u, v); None if too few
    pixels in the patch have a valid reading (see MIN_VALID_DEPTH_FRACTION).

    Handles both sim (float32 metres) and real robot (uint16 millimetres).
    """
    h, w = depth.shape[:2]
    u0, u1 = max(0, u - r), min(w, u + r + 1)
    v0, v1 = max(0, v - r), min(h, v + r + 1)
    patch = depth[v0:v1, u0:u1].astype(np.float64)

    if np.issubdtype(depth.dtype, np.integer):
        patch = patch / 1000.0          # uint16 millimetres -> metres

    valid = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 10.0)]
    if valid.size == 0 or valid.size < MIN_VALID_DEPTH_FRACTION * patch.size:
        return None
    return float(np.median(valid))


def _deproject(info, u, v, z):
    """Pixel (u, v) + depth z -> 3D point in the camera optical frame."""
    fx, fy = info.k[0], info.k[4]
    cx, cy = info.k[2], info.k[5]
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    return (x, y, z)


def _surface_to_center(point_cam, radius):
    """Push a point on the ball's near surface back to its centre, along the
    camera ray (camera is at the optical-frame origin)."""
    x, y, z = point_cam
    d = (x * x + y * y + z * z) ** 0.5
    if d == 0:
        return point_cam
    s = (d + radius) / d
    return (x * s, y * s, z * s)


def _to_floor_frame(node, point_cam, camera_frame, frame=None, stamp=None):
    """Transform a camera-frame point into frame (default FLOOR_FRAME) via TF, with
    retries. stamp: when the image was taken (see lookup())."""
    frame = FLOOR_FRAME if frame is None else frame
    ps = PointStamped()
    ps.header.frame_id = camera_frame
    ps.header.stamp = Time().to_msg()
    ps.point.x, ps.point.y, ps.point.z = point_cam

    for _ in range(30):
        try:
            tf = _lookup_at(node, frame, camera_frame, stamp)
            out = do_transform_point(ps, tf)
            return (out.point.x, out.point.y, out.point.z)
        except Exception as e:               # TF not ready yet -> retry
            node.get_logger().warn(f'find_ball: TF {camera_frame}->{frame} not ready ({e})')
            time.sleep(0.1)
    node.get_logger().error(f'find_ball: gave up on TF {camera_frame}->{frame}')
    return None


STAMPED_TF_WAIT = 0.1       # s to wait for the TF at an image's time before using the latest


def _lookup_at(node, frame, source, stamp=None):
    """TF frame <- source at stamp (a builtin_interfaces Time, e.g. an image's
    header.stamp), or the latest one if stamp is None or that time isn't
    available. Using the image's time matters while the head moves (tracking):
    with the latest TF, a frame taken ~0.1 s earlier with the head turning at
    1-2 rad/s puts the ball tens of cm off. Raises if neither works."""
    if stamp is not None and (stamp.sec or stamp.nanosec):
        try:
            return node.tf2_buffer.lookup_transform(frame, source, Time.from_msg(stamp),
                                                    timeout=Duration(seconds=STAMPED_TF_WAIT))
        except Exception:                    # not buffered (yet): fall back to the latest
            pass
    return node.tf2_buffer.lookup_transform(frame, source, Time(), timeout=Duration(seconds=1.0))


def lookup(node, frame, camera_frame, stamp=None):
    """TF frame <- camera_frame (at stamp if given, see _lookup_at), or None (logged)."""
    try:
        return _lookup_at(node, frame, camera_frame, stamp)
    except Exception as e:                   # tf2 lookup / extrapolation errors
        node.get_logger().error(f'find_ball: no TF {camera_frame}->{frame} ({e})')
        return None


def transform_matrix(tf):
    """4x4 matrix of a TransformStamped."""
    q, tr = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [tr.x, tr.y, tr.z]
    return m


def _crop_mask(mask, roi):
    """mask with everything outside roi = (u0, v0, u1, v1) cleared."""
    u0, v0, u1, v1 = (int(round(c)) for c in roi)
    h, w = mask.shape[:2]
    u0, u1 = max(0, min(u0, w)), max(0, min(u1, w))
    v0, v1 = max(0, min(v0, h)), max(0, min(v1, h))
    out = np.zeros_like(mask)
    out[v0:v1, u0:u1] = mask[v0:v1, u0:u1]
    return out


def pixels_to_points(us, vs, depth, info, sx, sy, cam_to_frame):
    """3D points (3 x N, in the frame cam_to_frame maps to) of colour-image pixels
    (us, vs), from the depth image, and a mask of which had valid depth.

    depth: uint16 mm or float metres; info: the depth CameraInfo; sx, sy: depth
    pixels per colour pixel; cam_to_frame: 4x4 (see transform_matrix)."""
    du = np.clip(np.round(us * sx).astype(int), 0, depth.shape[1] - 1)
    dv = np.clip(np.round(vs * sy).astype(int), 0, depth.shape[0] - 1)
    z = depth[dv, du].astype(np.float64)
    if depth.dtype == np.uint16:
        z = z / 1000.0
    valid = np.isfinite(z) & (z > 0.05) & (z < 10.0)
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    cam = np.stack([(du - cx) * z / fx, (dv - cy) * z / fy, z, np.ones_like(z)])
    return (cam_to_frame @ cam)[:3], valid


def _remove_excluded(mask, depth, info, sx, sy, cam_to_frame, exclude):
    """mask with the white pixels that belong to an Exclusion cleared. Each white
    pixel with valid depth is placed in 3D (in the detection frame) and checked
    against the exclusions (plus their immediate neighbours in the image);
    pixels with no depth are otherwise kept."""
    vs, us = np.nonzero(mask)
    if len(us) == 0:
        return mask
    world, valid = pixels_to_points(us, vs, depth, info, sx, sy, cam_to_frame)
    rng = np.linalg.norm(world - cam_to_frame[:3, 3:4], axis=0)
    pixel_width = rng / info.k[0] / max(sx, 1e-6)
    drop = np.zeros(len(us), bool)
    for e in exclude:
        r = np.hypot(world[0] - e.x, world[1] - e.y)
        radius = np.interp(world[2], e.heights, e.radii) + EXCLUDE_PIXEL_MARGIN * pixel_width
        drop |= valid & (r < radius)
    out = mask.copy()
    out[vs[drop], us[drop]] = 0
    # Also clear the pixels right next to the removed ones: slivers of the
    # object's edge that just escaped (their depth is slightly off) always touch
    # it, while a ball beside it only loses a one-pixel rim on that side.
    removed = np.zeros_like(mask)
    removed[vs[drop], us[drop]] = 255
    out[cv2.dilate(removed, np.ones((3, 3), np.uint8)) > 0] = 0
    return out
