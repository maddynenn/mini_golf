"""Pointing the head camera.

    look_at(node, point, frame)          turn the head so the camera faces a 3D point
    follow(node, point, frame)           the same without blocking, rate-limited (tracking)
    pan_tilt_for(point, pan_axis, tilt_axis)   the maths, no ROS
    pixel_correction(u, v, k)            (d_pan, d_tilt) that would centre pixel (u, v)
    angle_off_axis(node, point, frame)   how far point is from the camera's centre line

Conventions (the same ones the rest of the code uses: ball_detector's
HEAD_PAN = 0 looks forward, HEAD_TILT = -0.8 looks down at the floor):

    joint_head_pan   0 = looking along base_link +x (forward), positive = turning
                     left (counterclockwise seen from above). Limits -3.9 .. 1.5
                     rad (stretch_description), so it can look round the right
                     side to the back but only ~86 deg to the left.
    joint_head_tilt  0 = level, negative = looking down. Limits -1.53 .. 0.79 rad.

Pan and tilt are worked out in base_link from where the pan and tilt axes are
(TF link_head_pan / link_head_tilt). The camera sits a few cm from the tilt axis,
which this ignores: the point ends up within a few degrees of the image centre.
Use pixel_correction() to centre it exactly from what the camera sees.
"""
import math
import time

from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point

PAN_MIN, PAN_MAX = -3.9, 1.5        # rad (URDF joint_head_pan limits)
TILT_MIN, TILT_MAX = -1.53, 0.79    # rad (URDF joint_head_tilt limits)
PAN_FRAME = 'link_head_pan'         # its origin is on the pan axis
TILT_FRAME = 'link_head_tilt'       # its origin is on the tilt axis
BASE_FRAME = 'base_link'
CAMERA_FRAME = 'camera_color_optical_frame'   # z = viewing direction
SETTLE_TIME = 0.5                   # s after a blocking look_at, for the image to steady

FOLLOW_MIN_INTERVAL = 0.25          # s between follow() commands. The driver runs one goal at a
                                    # time and rejects a new one within 0.2 s of the last while
                                    # it is still running, so faster than ~4 Hz is wasted. A
                                    # new goal also takes over from a running arm move, so don't
                                    # follow() while the arm is moving (see perception/tracker.py)
FOLLOW_MIN_CHANGE = 0.02            # rad, smaller changes aren't sent (no jitter)

# The head camera is mounted on its side: the raw image is the upright view
# turned 90 deg counterclockwise (ball_detector.save_debug_images turns it back).
# So in the raw image, +u (right) is "down" in the world and -v (up) is "right".
# TODO (robot, R1): confirm with run_look_at.py; flip CAMERA_ROTATED_CCW if the
# pixel correction moves the head the wrong way.
CAMERA_ROTATED_CCW = True


# --- The maths (no ROS) ---

def clamp(value, lo, hi):
    return min(max(value, lo), hi)


def choose_pan(angle, lo=PAN_MIN, hi=PAN_MAX):
    """The pan (rad) that faces angle (any value): angle +/- 2 pi if that is in
    the joint's range, else the nearest limit."""
    candidates = [angle + k * 2 * math.pi for k in (-2, -1, 0, 1, 2)]
    inside = [a for a in candidates if lo <= a <= hi]
    if inside:
        return min(inside, key=lambda a: abs(a))
    return min((lo, hi), key=lambda limit: min(abs(c - limit) for c in candidates))


def pan_tilt_for(point, pan_axis, tilt_axis):
    """(pan, tilt) in rad to face point. All three are (x, y, z) in base_link:
    pan_axis is any point on the pan axis, tilt_axis the tilt axis's position."""
    px, py, pz = point
    pan = choose_pan(math.atan2(py - pan_axis[1], px - pan_axis[0]))
    horizontal = math.hypot(px - tilt_axis[0], py - tilt_axis[1])
    tilt = clamp(math.atan2(pz - tilt_axis[2], horizontal), TILT_MIN, TILT_MAX)
    return pan, tilt


def pixel_correction(u, v, k, rotated_ccw=CAMERA_ROTATED_CCW):
    """(d_pan, d_tilt) in rad that would bring raw-image pixel (u, v) to the
    image centre. k: the camera's 3x3 intrinsics as a flat list (CameraInfo.k)."""
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    if rotated_ccw:
        right = -math.atan2(v - cy, fy)      # raw -v is world "right"
        down = math.atan2(u - cx, fx)        # raw +u is world "down"
    else:
        right = math.atan2(u - cx, fx)
        down = math.atan2(v - cy, fy)
    return -right, -down                     # pan left is +, tilt up is +


# --- With ROS ---

def to_base(node, point, frame, timeout=1.0):
    """point (x, y, z) in frame -> base_link, or None if TF isn't available."""
    if frame == BASE_FRAME:
        return tuple(point)
    ps = PointStamped()
    ps.header.frame_id = frame
    ps.point.x, ps.point.y, ps.point.z = (float(c) for c in point)
    try:
        tf = node.tf2_buffer.lookup_transform(BASE_FRAME, frame, Time(),
                                              timeout=Duration(seconds=timeout))
    except Exception as e:      # tf2 lookup / extrapolation errors
        node.get_logger().error(f'head: no TF {frame} -> {BASE_FRAME}: {e}')
        return None
    out = do_transform_point(ps, tf).point
    return (out.x, out.y, out.z)


def axis_positions(node, timeout=1.0):
    """((x, y, z) of the pan axis, (x, y, z) of the tilt axis) in base_link, or None."""
    out = []
    for frame in (PAN_FRAME, TILT_FRAME):
        try:
            t = node.tf2_buffer.lookup_transform(BASE_FRAME, frame, Time(),
                                                 timeout=Duration(seconds=timeout)).transform.translation
        except Exception as e:  # tf2 lookup / extrapolation errors
            node.get_logger().error(f'head: no TF {BASE_FRAME} -> {frame}: {e}')
            return None
        out.append((t.x, t.y, t.z))
    return tuple(out)


def angle_off_axis(node, point, frame, camera_frame=CAMERA_FRAME):
    """Angle (rad) between the camera's viewing direction and the line to point,
    or None if TF isn't available. Used to check look_at() on the robot."""
    if frame == camera_frame:
        x, y, z = point
    else:
        ps = PointStamped()
        ps.header.frame_id = frame
        ps.point.x, ps.point.y, ps.point.z = (float(c) for c in point)
        try:
            tf = node.tf2_buffer.lookup_transform(camera_frame, frame, Time(),
                                                  timeout=Duration(seconds=1.0))
        except Exception as e:  # tf2 lookup / extrapolation errors
            node.get_logger().error(f'head: no TF {frame} -> {camera_frame}: {e}')
            return None
        out = do_transform_point(ps, tf).point
        x, y, z = out.x, out.y, out.z
    return math.atan2(math.hypot(x, y), z)      # optical frame: z is the viewing direction


def head_goal(node, point, frame):
    """{'joint_head_pan': pan, 'joint_head_tilt': tilt} facing point, or None."""
    p = to_base(node, point, frame)
    axes = axis_positions(node)
    if p is None or axes is None:
        return None
    pan, tilt = pan_tilt_for(p, *axes)
    return {'joint_head_pan': pan, 'joint_head_tilt': tilt}


def look_at(node, point, frame, blocking=True, velocity=None):
    """Turn the head so the camera faces point ((x, y, z) in frame; z = 0 is the
    floor in base_link, map and odom). Head moves only happen in position mode.
    Returns the goal sent, or None if TF wasn't available."""
    goal = head_goal(node, point, frame)
    if goal is None:
        return None
    pose = goal if velocity is None else {j: (p, float(velocity)) for j, p in goal.items()}
    node.move_to_pose(pose, blocking=blocking)
    if blocking:
        time.sleep(SETTLE_TIME)
    node.head_last_goal = goal
    node.head_last_time = time.time()
    return goal


def follow(node, point, frame, velocity=None):
    """Non-blocking look_at for tracking: sends at most every FOLLOW_MIN_INTERVAL
    and only if the goal changed by FOLLOW_MIN_CHANGE. Returns the goal if sent."""
    now = time.time()
    if now - getattr(node, 'head_last_time', 0.0) < FOLLOW_MIN_INTERVAL:
        return None
    goal = head_goal(node, point, frame)
    if goal is None:
        return None
    last = getattr(node, 'head_last_goal', None)
    if last is not None and all(abs(goal[j] - last[j]) < FOLLOW_MIN_CHANGE for j in goal):
        return None
    pose = goal if velocity is None else {j: (p, float(velocity)) for j, p in goal.items()}
    node.move_to_pose(pose, blocking=False)
    node.head_last_goal = goal
    node.head_last_time = now
    return goal
