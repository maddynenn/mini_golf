"""Drive the base to a pose using wheel odometry only (no map, no Nav2).

For testing in a room that doesn't match the map: the ball, the target and the
robot are all in the odom frame, which is accurate over a few metres and never
jumps (AMCL corrections don't touch it).

    odom_drive.go_to(node, (x, y, yaw), avoid=ball_xy)   # True if it got there

The route is straight lines: if the straight line would pass within
AVOID_RADIUS of the ball, one waypoint beside the ball is added so the robot
goes around it. The lidar stop zone (goal.path_blocked) stops it if something
is in front; there is no other obstacle avoidance, so keep the area clear.
Needs goal.setup(node) (cmd_vel publisher and lidar subscription). Tucks the
club first if it is out (drive_guard).
"""
import math
import time

from geometry_msgs.msg import Twist
import hello_helpers.hello_misc as hm

from mini_golf.navigation import base, drive_guard, goal
from mini_golf.robot_specs import ROBOT_RADIUS
from mini_golf.ros_utils import floor_pose

AVOID_RADIUS = ROBOT_RADIUS + 0.20   # m, keep the robot's centre this far from the ball
WAYPOINT_RADIUS = AVOID_RADIUS + 0.25  # m, how far beside the ball the detour waypoint is
POS_TOL = 0.04                       # m
YAW_TOL = math.radians(2)
MAX_V, MIN_V = 0.15, 0.03            # m/s
MAX_W, MIN_W = 0.5, 0.12             # rad/s
HEADING_TOL = 0.12                   # rad, turn in place first if pointing further off than this
BLOCKED_TIMEOUT = 10.0               # s
TIMEOUT = 90.0                       # s for the whole move
RATE = 20.0                          # Hz


def segment_distance(p, a, b):
    """Distance from point p to the segment a-b."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def route(start_xy, goal_xy, ball_xy=None, radius=AVOID_RADIUS, waypoint_radius=WAYPOINT_RADIUS):
    """Points to drive through to goal_xy (the goal last), going around the ball."""
    if ball_xy is None or segment_distance(ball_xy, start_xy, goal_xy) >= radius:
        return [goal_xy]
    dx, dy = goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1]
    L = math.hypot(dx, dy) or 1.0
    nx, ny = -dy / L, dx / L                       # left of the start -> goal line
    side = (ball_xy[0] - start_xy[0]) * nx + (ball_xy[1] - start_xy[1]) * ny
    if abs(side) < 1e-6:                           # ball dead on the line: pass on the right
        side = 1.0
    s = -1.0 if side > 0 else 1.0                  # pass on the other side from the ball
    wp = (ball_xy[0] + s * waypoint_radius * nx, ball_xy[1] + s * waypoint_radius * ny)
    return [wp, goal_xy]


def go_to(node, target, avoid=None):
    """Drive to target (x, y, yaw) in odom, around the ball at avoid. True if reached."""
    log = node.get_logger()
    if not drive_guard.require_safe_arm(node):
        return False
    node.switch_to_navigation_mode()
    time.sleep(1.0)
    x, y, _ = _pose(node)
    points = route((x, y), target[:2], avoid)
    log.info('odom_drive: route ' + ' -> '.join(f'({px:.2f}, {py:.2f})' for px, py in points)
             + f', then face {target[2]:.2f}')
    deadline = time.time() + TIMEOUT
    try:
        for p in points:
            if not _drive_to_point(node, p, deadline):
                return False
        if not _turn_to(node, target[2], deadline):
            return False
    finally:
        base.stop_base(node)
    x, y, a = _pose(node)
    log.info(f'odom_drive: at ({x:.2f}, {y:.2f}, {a:.2f}), '
             f'{math.hypot(target[0] - x, target[1] - y) * 100:.0f} cm and '
             f'{math.degrees(hm.angle_diff_rad(target[2], a)):+.1f} deg from the target')
    return True


def _pose(node):
    (x, y, a), _ = floor_pose(node)   # odom frame
    return x, y, a


def _drive_to_point(node, p, deadline):
    log = node.get_logger()
    blocked_since = None
    while time.time() < deadline:
        x, y, a = _pose(node)
        dist = math.hypot(p[0] - x, p[1] - y)
        if dist <= POS_TOL:
            return True
        err = hm.angle_diff_rad(math.atan2(p[1] - y, p[0] - x), a)
        if abs(err) > HEADING_TOL:
            _publish(node, 0.0, _clamp(1.5 * err, MIN_W, MAX_W))
        else:
            v = _clamp(0.6 * dist, MIN_V, MAX_V)
            if goal.path_blocked(node, v):
                if blocked_since is None:
                    log.warn('odom_drive: something in the way, waiting')
                    blocked_since = time.time()
                elif time.time() - blocked_since > BLOCKED_TIMEOUT:
                    log.error('odom_drive: still blocked, giving up')
                    return False
                _publish(node, 0.0, 0.0)
            else:
                blocked_since = None
                _publish(node, v, 1.5 * err)
        time.sleep(1.0 / RATE)
    log.error('odom_drive: timed out')
    return False


def _turn_to(node, yaw, deadline):
    while time.time() < deadline:
        _, _, a = _pose(node)
        err = hm.angle_diff_rad(yaw, a)
        if abs(err) <= YAW_TOL:
            return True
        _publish(node, 0.0, _clamp(1.5 * err, MIN_W, MAX_W))
        time.sleep(1.0 / RATE)
    node.get_logger().error('odom_drive: timed out turning')
    return False


def _clamp(value, lo, hi):
    return math.copysign(min(max(abs(value), lo), hi), value)


def _publish(node, v, w):
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = float(v), float(w)
    node.nav_cmd_vel.publish(cmd)
