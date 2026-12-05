"""Lining up a shot: drive to the spot beside the ball, facing the target.

    shot_pose(ball, target)                       where to stand (x, y, yaw), no ROS
    line_up(node, ball, target)                   drive there, in either mode:
      line_up_with_ball(node, ball, target)       real course: Nav2 (map frame)
      line_up_with_ball_odom(node, ball, target)  test room: wheel odometry (odom frame)

The swing moves the club head forward (+x of the robot) past
swing.CLUB_HEAD_AT_IMPACT, on the robot's right side. So the robot faces the
target, standing to the side of the ball so the ball sits exactly where the club
head passes: the ball then goes forward, toward the target. Everything is in
one frame: course.world_frame() (map, or odom in the test room). The
line_up functions need navigation.goal.setup(node) first.
"""
import math

from mini_golf.game import course
from mini_golf.manipulation.swing import CLUB_HEAD_AT_IMPACT
from mini_golf.navigation import ball_obstacle, goal, odom_drive


def shot_pose(ball_xy, target_xy, head_xy=CLUB_HEAD_AT_IMPACT):
    """(x, y, yaw) for the robot so the club head at impact is on the ball and the
    swing sends it toward the target. head_xy is the club head in base_link
    (forward, left) at impact. All in the map frame."""
    dx, dy = target_xy[0] - ball_xy[0], target_xy[1] - ball_xy[1]
    if math.hypot(dx, dy) < 1e-6:
        raise ValueError('ball is on the target')
    yaw = math.atan2(dy, dx)                 # face the target
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = head_xy
    # base = ball - R(yaw) * head
    return (ball_xy[0] - (c * hx - s * hy), ball_xy[1] - (s * hx + c * hy), yaw)


def line_up_with_ball(node, ball_xy, target_xy):
    """Drive beside the ball, facing the target, so the swing sends the ball
    toward the target. ball_xy, target_xy: map frame.

    Returns True if Nav2 reached the pose.
    """
    x, y, yaw = shot_pose(ball_xy, target_xy)
    node.get_logger().info(
        f'line_up_with_ball: ball ({ball_xy[0]:.2f}, {ball_xy[1]:.2f}), target '
        f'({target_xy[0]:.2f}, {target_xy[1]:.2f}) -> going to ({x:.2f}, {y:.2f}, {yaw:.2f}) in map, '
        f'ball {math.hypot(*CLUB_HEAD_AT_IMPACT):.2f} m off the robot\'s right side')
    # Nav2 can't see the ball (too low for the lidar), so mark it on the costmaps
    # or the robot drives straight through it on the way to the spot beside it.
    if not hasattr(node, 'ball_obstacle_pub'):
        ball_obstacle.setup(node)
    ball_obstacle.set(node, ball_xy)
    try:
        return goal.go_to(node, x, y, yaw)
    finally:
        ball_obstacle.clear(node)


def line_up_with_ball_odom(node, ball_xy, target_xy):
    """Test mode (no map): same shot pose, everything in the odom frame, driven on
    wheel odometry around the ball (navigation/odom_drive.py). True if reached."""
    x, y, yaw = shot_pose(ball_xy, target_xy)
    node.get_logger().info(
        f'line_up_with_ball_odom: ball ({ball_xy[0]:.2f}, {ball_xy[1]:.2f}), target '
        f'({target_xy[0]:.2f}, {target_xy[1]:.2f}) -> going to ({x:.2f}, {y:.2f}, {yaw:.2f}) in odom')
    return odom_drive.go_to(node, (x, y, yaw), avoid=ball_xy)


def line_up(node, ball_xy, target_xy):
    """line_up_with_ball() (Nav2) on the real course, and in the test room with
    test_room_driver: nav2; line_up_with_ball_odom() in the test room otherwise
    (course.uses_nav2()). ball_xy, target_xy: course.world_frame()."""
    drive = line_up_with_ball if course.uses_nav2() else line_up_with_ball_odom
    return drive(node, ball_xy, target_xy)
