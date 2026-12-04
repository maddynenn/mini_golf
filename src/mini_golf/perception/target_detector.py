"""Finding the target (a white bowling pin) near where it is supposed to be.

    locate_target(node, expected, shape, frame)   TargetEstimate from the camera
                                                  and lidar, or the set position
    measure_target(node, expected, shape, frame, n)   median of n readings, for
                                                  checking whether the pin moved
    exclusion(estimate, shape)                    for ball_detector's exclude=

The target's position is set in config/course.yaml and it is always near that
(within MATCH_RADIUS). Detections further away are ignored, and when nothing is
detected the set position is used (source 'config').

Camera: the white pixels with valid depth are placed in 3D. Those within
SEARCH_RADIUS of the expected position must form an upright, pin-sized object
standing on the floor. Lidar (/scan_filtered, 17 cm up, where the pin is ~11 cm
across): a short cluster of returns of the right width. Both only see the near
side of the pin, so their centres are pushed back from the sensor by pi/4 of
the pin's radius, the average depth of a cylinder's visible half.

shape is a target shape (game.course.TARGET_SHAPE: height, max_diameter,
base_diameter, diameter_at_ball_height). The pure parts (camera_estimate,
lidar_estimate, fuse) take plain numbers and arrays.
"""
import math
from collections import namedtuple

import numpy as np

from mini_golf.perception import ball_detector

SEARCH_RADIUS = 0.6         # m around the expected position to look for the target
MATCH_RADIUS = 0.5          # m, detections further than this from the set position are ignored
AGREE_DIST = 0.03           # m, camera and lidar closer than this are averaged
MIN_CAMERA_POINTS = 30      # white 3D points needed to call it the target
ISOLATION_RING = 0.10       # m, the ring just outside the target's width...
MAX_RING_FRACTION = 0.3     # ...may hold at most this many points per target point (a wall
                            # carries on past the target's width; a pin stands alone)
MIN_VISIBLE_HEIGHT = 0.20   # m, the white points must reach at least this high...
MAX_BASE_HEIGHT = 0.08      # m, ...and start at most this high (it stands on the floor)
HEIGHT_MARGIN = 0.08        # m, points up to the target's height + this count
CELL = 0.02                 # m, grid for finding the densest spot
LIDAR_HEIGHT_FRACTION = 0.917  # the pin's width at the lidar's height (17 cm) / its widest
                               # (measured in R1: 11.1 of 12.1 cm)
LIDAR_GAP = 0.03            # m (+ 1.5 beam spacings at that range): further apart starts a new cluster
WIDTH_TOLERANCE = 0.05      # m, cluster width may be off the expected by this much
MIN_LIDAR_POINTS = 3

TargetEstimate = namedtuple('TargetEstimate', 'x y source camera lidar')
# x, y: best position in the frame; source: 'camera+lidar', 'camera', 'lidar'
# or 'config'; camera / lidar: each sensor's (x, y) if it saw the target, else None.


# --- The maths (no ROS) ---

def _push_back(center, sensor_xy, radius):
    """center moved away from the sensor by pi/4 * radius (visible half -> axis)."""
    dx, dy = center[0] - sensor_xy[0], center[1] - sensor_xy[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return center
    k = math.pi / 4 * radius / d
    return (center[0] + dx * k, center[1] + dy * k)


def camera_estimate(points, expected, camera_xy, shape):
    """The target's (x, y) from white 3D points (3 x N array in the frame), or None.

    Keeps points below the target's height, finds the densest CELL within
    SEARCH_RADIUS of expected, and takes the points within max_diameter of it.
    They must be enough (MIN_CAMERA_POINTS), start near the floor, reach
    MIN_VISIBLE_HEIGHT, be no wider than the target allows, and stand alone
    (few points in the ring just outside: not part of a wall).
    """
    pts = np.asarray(points, float)
    if pts.size == 0:
        return None
    pts = pts[:, (pts[2] > -0.05) & (pts[2] < shape.height + HEIGHT_MARGIN)]
    near = pts[:, np.hypot(pts[0] - expected[0], pts[1] - expected[1]) < SEARCH_RADIUS]
    if near.shape[1] < MIN_CAMERA_POINTS:
        return None
    cells = np.floor(near[:2] / CELL).astype(int)
    keys, counts = np.unique(cells.T, axis=0, return_counts=True)
    cx, cy = (keys[np.argmax(counts)] + 0.5) * CELL
    r = np.hypot(pts[0] - cx, pts[1] - cy)        # all points, so a wall isn't cut short
    obj = pts[:, r < shape.max_diameter]
    if obj.shape[1] < MIN_CAMERA_POINTS:
        return None
    ring = np.count_nonzero((r >= shape.max_diameter) & (r < shape.max_diameter + ISOLATION_RING))
    if ring > MAX_RING_FRACTION * obj.shape[1]:
        return None
    if obj[2].min() > MAX_BASE_HEIGHT or obj[2].max() < MIN_VISIBLE_HEIGHT:
        return None
    # width across the line of sight
    mx, my = float(np.median(obj[0])), float(np.median(obj[1]))
    ux, uy = mx - camera_xy[0], my - camera_xy[1]
    d = math.hypot(ux, uy) or 1.0
    across = (obj[0] - mx) * (-uy / d) + (obj[1] - my) * (ux / d)
    width = float(np.percentile(across, 95) - np.percentile(across, 5))
    if width > shape.max_diameter + WIDTH_TOLERANCE:
        return None
    mean_radius = (shape.diameter_at_ball_height + shape.max_diameter) / 4
    return _push_back((mx, my), camera_xy, mean_radius)


def lidar_estimate(points_xy, expected, lidar_xy, shape, beam_spacing=math.radians(0.5)):
    """The target's (x, y) from lidar returns ((x, y) in the frame, in scan
    order), or None: the cluster nearest expected whose width matches the
    target at the lidar's height. beam_spacing (rad): the scan's angle
    increment. A far pin is only a few beams wide, and the end beams fall up to
    one spacing inside its edges on each side, so the measured width can be
    short by up to 2 * spacing * range."""
    diameter = LIDAR_HEIGHT_FRACTION * shape.max_diameter
    pts = [p for p in points_xy if math.hypot(p[0] - expected[0], p[1] - expected[1]) < SEARCH_RADIUS]
    clusters, current = [], []
    for p in pts:
        # neighbouring returns on one object are about spacing * range apart
        gap = LIDAR_GAP + 1.5 * beam_spacing * math.hypot(p[0] - lidar_xy[0], p[1] - lidar_xy[1])
        if current and math.hypot(p[0] - current[-1][0], p[1] - current[-1][1]) > gap:
            clusters.append(current)
            current = []
        current.append(p)
    if current:
        clusters.append(current)
    best = None
    for c in clusters:
        if len(c) < MIN_LIDAR_POINTS:
            continue
        width = math.hypot(c[-1][0] - c[0][0], c[-1][1] - c[0][1])
        center = (sum(p[0] for p in c) / len(c), sum(p[1] for p in c) / len(c))
        short_by = 2 * beam_spacing * math.hypot(center[0] - lidar_xy[0], center[1] - lidar_xy[1])
        if not diameter - short_by - WIDTH_TOLERANCE <= width <= diameter + WIDTH_TOLERANCE:
            continue
        dist = math.hypot(center[0] - expected[0], center[1] - expected[1])
        if best is None or dist < best[0]:
            best = (dist, center)
    if best is None:
        return None
    return _push_back(best[1], lidar_xy, diameter / 2)


def fuse(expected, camera=None, lidar=None):
    """TargetEstimate from the set position and each sensor's estimate (or None)."""
    def ok(p):
        return p is not None and math.hypot(p[0] - expected[0], p[1] - expected[1]) <= MATCH_RADIUS
    cam = camera if ok(camera) else None
    lid = lidar if ok(lidar) else None
    if cam and lid and math.hypot(cam[0] - lid[0], cam[1] - lid[1]) <= AGREE_DIST:
        return TargetEstimate((cam[0] + lid[0]) / 2, (cam[1] + lid[1]) / 2, 'camera+lidar', cam, lid)
    if cam:
        return TargetEstimate(cam[0], cam[1], 'camera', cam, lid)
    if lid:
        return TargetEstimate(lid[0], lid[1], 'lidar', cam, lid)
    return TargetEstimate(expected[0], expected[1], 'config', None, None)


def exclusion(estimate, shape):
    """ball_detector.Exclusion for the target at estimate (x, y)."""
    return ball_detector.pin_exclusion(estimate[0], estimate[1], shape)


# --- With ROS ---

def camera_points(node, frame):
    """(white 3D points 3 x N in frame, camera (x, y) in frame), or (None, None)."""
    color, depth_msg, info = node.latest_color, node.latest_depth, node.depth_info
    if color is None or depth_msg is None or info is None:
        return None, None
    bridge = ball_detector._bridge
    bgr = bridge.imgmsg_to_cv2(color, desired_encoding='bgr8')
    depth = bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
    tf = ball_detector.lookup(node, frame, depth_msg.header.frame_id, depth_msg.header.stamp)
    if tf is None:
        return None, None
    m = ball_detector.transform_matrix(tf)
    vs, us = np.nonzero(ball_detector.white_mask(bgr))
    pts, valid = ball_detector.pixels_to_points(us, vs, depth, info, depth.shape[1] / bgr.shape[1],
                                                depth.shape[0] / bgr.shape[0], m)
    return pts[:, valid], (m[0, 3], m[1, 3])


def lidar_points(node, frame):
    """(lidar returns [(x, y), ...] in frame in scan order, lidar (x, y), angle
    increment), or (None, None, None).
    Needs goal.setup(node) (it subscribes to /scan_filtered as node.nav_scan)."""
    scan = getattr(node, 'nav_scan', None)
    if scan is None:
        return None, None, None
    tf = ball_detector.lookup(node, frame, scan.header.frame_id, scan.header.stamp)
    if tf is None:
        return None, None, None
    m = ball_detector.transform_matrix(tf)
    pts = []
    for i, r in enumerate(scan.ranges):
        if not (scan.range_min <= r <= scan.range_max) or not math.isfinite(r):
            continue
        a = scan.angle_min + i * scan.angle_increment
        p = m @ np.array([r * math.cos(a), r * math.sin(a), 0.0, 1.0])
        pts.append((float(p[0]), float(p[1])))
    return pts, (m[0, 3], m[1, 3]), abs(scan.angle_increment)


def locate_target(node, expected, shape, frame, use_camera=True, use_lidar=True):
    """TargetEstimate from the latest camera frame and lidar scan. The camera only
    helps if the head is pointed at the target (head.look_at)."""
    cam = lid = None
    if use_camera:
        pts, cam_xy = camera_points(node, frame)
        if pts is not None:
            cam = camera_estimate(pts, expected, cam_xy, shape)
    if use_lidar:
        pts, lidar_xy, spacing = lidar_points(node, frame)
        if pts is not None:
            lid = lidar_estimate(pts, expected, lidar_xy, shape, spacing)
    est = fuse(expected, cam, lid)
    node.target_estimate = est
    return est


def measure_target(node, expected, shape, frame, n=5, frame_timeout=3.0):
    """Median of n readings (each on a fresh camera frame) as a TargetEstimate
    with the most common source, or the set position if nothing saw it."""
    readings = []
    for _ in range(n):
        ball_detector.wait_for_fresh_frames(node, frame_timeout)
        est = locate_target(node, expected, shape, frame)
        if est.source != 'config':
            readings.append(est)
    if not readings:
        return fuse(expected)
    x = float(np.median([r.x for r in readings]))
    y = float(np.median([r.y for r in readings]))
    sources = [r.source for r in readings]
    best = max(set(sources), key=sources.count)
    cams = [r.camera for r in readings if r.camera]
    lids = [r.lidar for r in readings if r.lidar]
    med = lambda ps: (float(np.median([p[0] for p in ps])), float(np.median([p[1] for p in ps]))) if ps else None  # noqa: E731
    return TargetEstimate(x, y, best, med(cams), med(lids))
