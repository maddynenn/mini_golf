"""Lining up a shot: drive to the spot behind the ball, facing the hole.

    shot_pose(ball, hole)                where to stand (x, y, yaw), no ROS
    line_up_with_ball(node, ball, hole)  drive there with Nav2

The robot stops SHOT_DISTANCE behind the ball on the line through the hole
and the ball, so the swing sends the ball toward the hole. Everything is in
the map frame. line_up_with_ball() needs navigation.goal.setup(node) first.
"""
import math

from mini_golf.navigation import goal

SHOT_DISTANCE = 0.5     # m, how far behind the ball (on the hole -> ball line) the robot stops


def shot_pose(ball_xy, hole_xy, dist=SHOT_DISTANCE):
    """(x, y, yaw) dist behind the ball on the line through the hole and the ball,
    on the side away from the hole, facing the hole. All in the map frame."""
    dx, dy = hole_xy[0] - ball_xy[0], hole_xy[1] - ball_xy[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        raise ValueError('ball is on the hole')
    ux, uy = dx / d, dy / d                  # unit vector ball -> hole
    return (ball_xy[0] - dist * ux, ball_xy[1] - dist * uy, math.atan2(uy, ux))


def line_up_with_ball(node, ball_xy, hole_xy):
    """Drive to the far side of the ball from the hole, facing the hole, so the
    swing sends the ball toward the hole. ball_xy, hole_xy: map frame.

    Returns True if Nav2 reached the pose.
    """
    x, y, yaw = shot_pose(ball_xy, hole_xy)
    node.get_logger().info(
        f'line_up_with_ball: ball ({ball_xy[0]:.2f}, {ball_xy[1]:.2f}), hole '
        f'({hole_xy[0]:.2f}, {hole_xy[1]:.2f}) -> going to ({x:.2f}, {y:.2f}, {yaw:.2f}) in map, '
        f'{SHOT_DISTANCE:.2f} m behind the ball')
    return goal.go_to(node, x, y, yaw)
