"""The robot's own body in the head camera's picture, so the ball detector can
ignore it. Pure logic (no ROS); ball_detector does the TF lookups.

    capsules(frame_points, joints)   the body as capsules (segment + radius) in base_link
    body_mask(caps, cam_from_base, intrinsics, sx, sy, width, height)
                                     the colour-image pixels they cover
    club_head(joints)                where the club head is (base_link)
    in_base(x, y)                    True if a floor point is under the base

Why (R1, 2026-12-03): a white square on the wrist (one of the ArUco markers, as
far as we can tell) was taken for the ball, so shots were lost. Its colour
pixels picked up the depth of the floor behind it, so it passed the detector's
"ball-sized and on the floor" checks. A check on where the detection lands
can't catch that; masking the body's pixels in the image can.

The arm links and markers come from TF (robot_state_publisher on the robot,
which knows the real wrist pitch and roll); the club isn't in TF, so it comes
from the measured club model (manipulation/club.py) and the wrist yaw. Radii
are generous: a ball hidden behind the arm can't be measured anyway. Check the
mask on the robot with scripts/run_detection.py, which saves debug_body.png.
"""
import math
from collections import namedtuple

import cv2
import numpy as np

from mini_golf.robot_specs import ARM_END_OUT_AT_NO_EXTENSION

ARM_RADIUS = 0.045                  # m round the telescoping arm's line (0.06 before R3: R3's
                                    # pictures showed the masked band wider than the arm, and
                                    # the arm close to the ball's line in the image)
Part = namedtuple('Part', 'a b radius')
# a, b: TF frames (b == a: a sphere); radius: m.
PARTS = [
    Part('link_lift', 'link_arm_l0', ARM_RADIUS),           # the arm
    Part('link_arm_l0', 'link_wrist_yaw', ARM_RADIUS),
    Part('link_wrist_yaw', 'link_gripper_s3_body', 0.07),   # wrist and gripper
    Part('link_gripper_s3_body', 'link_grasp_center', 0.06),
    Part('link_aruco_top_wrist', 'link_aruco_top_wrist', 0.05),     # ArUco markers
    Part('link_aruco_inner_wrist', 'link_aruco_inner_wrist', 0.05),
    Part('link_aruco_right_base', 'link_aruco_right_base', 0.06),
    Part('link_aruco_left_base', 'link_aruco_left_base', 0.06),
]
FRAMES = sorted({p.a for p in PARTS} | {p.b for p in PARTS})
CLUB_FROM = 'link_grasp_center'     # the club's shaft starts here...
CLUB_SHAFT_RADIUS = 0.03            # m
CLUB_HEAD_RADIUS = 0.04             # m, round the putter head's line (it is 27 cm long along
                                    # its face, which points out from the wrist at impact)
CLUB_HEAD_Z = 0.04                  # m, the head's middle above the floor
BASE_KEEP_OUT = 0.22                # m, a ball's centre can't be this close to base_link
                                    # (the base is ~0.34 m across, plus the ball's radius)
# ...nor inside the base's footprint, which reaches further back than forward
# (base_link is on the drive wheels' axle; the caster and the mast are behind it).
# R2: a false "ball" was found 0.32 m behind base_link, outside the circle above.
# (x_min, x_max, y_min, y_max) in base_link, with the ball's radius and a margin
# added; a rough outline (not measured: ~0.34 x 0.33 m plus the mast).
BASE_BOX = (-0.42, 0.15, -0.23, 0.23)
MARGIN_PX = 2                       # px added round every part (3 before R3)
STEP = 0.01                         # m between the points drawn along a part

Capsule = namedtuple('Capsule', 'a b radius')
# a, b: (x, y, z) in base_link; radius: m.


def club_head(joints, club_model=None):
    """(x, y, z) of the club head's middle in base_link, from the arm extension
    and the wrist yaw: the measured head position at yaw 0 (club_model.head, the
    loaded config/club.yaml by default) turned about the wrist yaw axis."""
    if club_model is None:
        from mini_golf.manipulation import club
        club_model = club.CLUB
    e, yaw = joints['wrist_extension'], joints['joint_wrist_yaw']
    hx, hy = club_model.head(e)
    wx, wy = hx, -(ARM_END_OUT_AT_NO_EXTENSION + e)          # the wrist yaw axis
    reach = wy - hy                                           # wrist to head at yaw 0
    return (wx + reach * math.sin(yaw), wy - reach * math.cos(yaw), CLUB_HEAD_Z)


def capsules(frame_points, joints=None, club_model=None):
    """[Capsule] in base_link. frame_points: {frame: (x, y, z) in base_link} for
    the frames found in TF (missing ones are skipped); joints: {name: position}
    (for the club; None = no club)."""
    out = []
    for p in PARTS:
        if p.a in frame_points and p.b in frame_points:
            out.append(Capsule(tuple(frame_points[p.a]), tuple(frame_points[p.b]), p.radius))
    if joints is not None and 'wrist_extension' in joints and 'joint_wrist_yaw' in joints:
        head = club_head(joints, club_model)
        if CLUB_FROM in frame_points:
            out.append(Capsule(tuple(frame_points[CLUB_FROM]), head, CLUB_SHAFT_RADIUS))
        out.append(Capsule(*club_head_ends(joints, club_model), CLUB_HEAD_RADIUS))
    return out


def club_head_ends(joints, club_model=None):
    """The putter head's two ends (x, y, z) in base_link: along its face, which
    points out from the wrist yaw axis, CLUB_TOE either side of its middle."""
    from mini_golf.game.feasibility import CLUB_TOE
    e = joints['wrist_extension']
    mx, my, mz = club_head(joints, club_model)
    wx, wy = mx, my                                    # direction from the wrist to the head
    if club_model is None:
        from mini_golf.manipulation import club
        club_model = club.CLUB
    wx0 = club_model.head(e)[0]
    wy0 = -(ARM_END_OUT_AT_NO_EXTENSION + e)
    dx, dy = wx - wx0, wy - wy0
    n = math.hypot(dx, dy) or 1.0
    ux, uy = dx / n, dy / n
    return ((mx - CLUB_TOE * ux, my - CLUB_TOE * uy, mz), (mx + CLUB_TOE * ux, my + CLUB_TOE * uy, mz))


def body_mask(caps, cam_from_base, k, sx, sy, width, height, margin_px=MARGIN_PX, step=STEP):
    """uint8 mask (height x width, 255 = body) of the colour-image pixels the
    capsules cover. cam_from_base: 4x4, base_link points -> the camera's optical
    frame; k: the depth camera's intrinsics (CameraInfo.k); sx, sy: depth pixels
    per colour pixel (as in ball_detector)."""
    mask = np.zeros((height, width), np.uint8)
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    for c in caps:
        a, b = np.array(c.a, float), np.array(c.b, float)
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / step)) + 1)
        pts = a[None, :] + np.linspace(0, 1, n)[:, None] * (b - a)[None, :]
        cam = cam_from_base[:3, :3] @ pts.T + cam_from_base[:3, 3:4]
        for x, y, z in cam.T:
            if z <= 0.05:
                continue                                  # behind (or at) the camera
            u, v = (fx * x / z + cx) / sx, (fy * y / z + cy) / sy
            r = c.radius * fx / z / sx + margin_px
            if -r <= u < width + r and -r <= v < height + r:
                cv2.circle(mask, (int(round(u)), int(round(v))), int(math.ceil(r)), 255, -1)
    return mask


def in_base(x, y, keep_out=BASE_KEEP_OUT, box=BASE_BOX):
    """True if a ball at (x, y) in base_link would be inside the robot's base."""
    return math.hypot(x, y) < keep_out or (box[0] <= x <= box[1] and box[2] <= y <= box[3])
