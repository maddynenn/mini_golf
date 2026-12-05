"""Lining up a shot: drive to the spot beside the ball, so the swing sends it
towards the target.

    shot_pose(ball, target)                       where to stand (x, y, yaw), no ROS
    shot_pose_for(ball, direction)                the same for a direction (rad)
    staging_pose(pose), pre_impact_pose(pose)     the same moved back along the heading
    drive_to_staging(node, ball, pose)            N2: the rough drive (Nav2 or odometry)
    line_up(node, ball, target)                   drive there, in either mode:
      line_up_with_ball(node, ball, target)       real course: Nav2 (map frame)
      line_up_with_ball_odom(node, ball, target)  test room: wheel odometry (odom frame)

The swing moves the club head forward (+x of the robot) past
swing.CLUB_HEAD_AT_IMPACT, on the robot's right side. So the robot faces the
target, standing to the side of the ball so the ball sits exactly where the club
head passes. The ball doesn't leave straight ahead, though: R1 measured it going
~28 deg left of the robot's heading at every speed (the club stays in contact
through an arc). So the robot faces the shot direction minus that bias
(shot_model.MODEL.direction_bias): about 28 deg right of the target. Everything is in
one frame: course.world_frame() (map, or odom in the test room). The
line_up functions need navigation.goal.setup(node) first.
"""
import math

from mini_golf.game import course, shot_model
from mini_golf.manipulation.swing import CLUB_HEAD_AT_IMPACT
from mini_golf.navigation import ball_obstacle, goal, odom_drive
from mini_golf.robot_specs import ROBOT_RADIUS

STAGING_BACKOFF = 0.5       # m: the rough drive (Nav2, +-0.15 m) stops this far back along
                            # the heading from the shot pose, with the ball ahead and to the
                            # right, in the head camera's view; N4 does the rest
PRE_IMPACT_AHEAD = 0.2      # m: N4 lines up with the ball this far in front of the club head
                            # (the robot hides the impact spot from the camera), then moves
                            # forward this far blind


def shot_pose_for(ball_xy, direction, head_xy=CLUB_HEAD_AT_IMPACT, bias=None):
    """(x, y, yaw) for the robot so the club head at impact is on the ball and the
    ball leaves in direction (rad, world frame). head_xy: the club head in
    base_link (forward, left) at impact. bias: where the ball goes relative to the
    robot's heading (rad, + = left; default the calibrated
    shot_model.MODEL.direction_bias), so the robot faces direction - bias."""
    bias = shot_model.MODEL.direction_bias if bias is None else bias
    yaw = direction - bias
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = head_xy
    # base = ball - R(yaw) * head
    return (ball_xy[0] - (c * hx - s * hy), ball_xy[1] - (s * hx + c * hy), yaw)


def shot_pose(ball_xy, target_xy, head_xy=CLUB_HEAD_AT_IMPACT, bias=None):
    """shot_pose_for() the direction from the ball to the target (a straight shot)."""
    dx, dy = target_xy[0] - ball_xy[0], target_xy[1] - ball_xy[1]
    if math.hypot(dx, dy) < 1e-6:
        raise ValueError('ball is on the target')
    return shot_pose_for(ball_xy, math.atan2(dy, dx), head_xy, bias)


def back_along(pose, d):
    """pose (x, y, yaw) moved d m back along its heading."""
    x, y, yaw = pose
    return (x - d * math.cos(yaw), y - d * math.sin(yaw), yaw)


def staging_pose(pose, backoff=STAGING_BACKOFF):
    """Where the rough drive (N2) goes: the shot pose moved back along its heading."""
    return back_along(pose, backoff)


def pre_impact_pose(pose, ahead=PRE_IMPACT_AHEAD):
    """Where N4 lines up: the shot pose moved back PRE_IMPACT_AHEAD, so the ball is
    that far in front of the club head and in the camera's view."""
    return back_along(pose, ahead)


STAGING_CLEARANCE = ROBOT_RADIUS + 0.05     # m, the staging pose must be this far from obstacles


def staging_problem(grid, pose, ball_xy, clearance=STAGING_CLEARANCE):
    """'' if the staging pose is usable, else why not: free on the obstacle grid
    (world.obstacles, or None to skip) and not on the ball."""
    if math.hypot(pose[0] - ball_xy[0], pose[1] - ball_xy[1]) < ROBOT_RADIUS + 0.1:
        return 'the staging pose is on the ball'
    if grid is not None and not grid.is_free(pose[0], pose[1], clearance):
        return 'the staging pose is not free of obstacles'
    return ''


def drive_to_staging(node, ball_xy, pose, grid=None, backoff=STAGING_BACKOFF):
    """N2: drive (club tucked: goal.go_to and odom_drive check it) to the
    staging pose for the shot pose, round the ball: Nav2 with the ball marked
    as an obstacle when course.uses_nav2(), else odom_drive round it. Returns
    (ok, reason). Needs navigation.goal.setup(node)."""
    staging = staging_pose(pose, backoff)
    why = staging_problem(grid, staging, ball_xy)
    if why:
        return False, why
    log = node.get_logger()
    log.info(f'staging: driving to ({staging[0]:.2f}, {staging[1]:.2f}, {staging[2]:.2f}) in '
             f'{course.world_frame()}, {backoff:.2f} m back from the shot pose')
    if course.uses_nav2():
        if not hasattr(node, 'ball_obstacle_pub'):
            ball_obstacle.setup(node)
        ball_obstacle.set(node, ball_xy)
        try:
            ok = goal.go_to(node, *staging)
        finally:
            ball_obstacle.clear(node)
    else:
        ok = odom_drive.go_to(node, staging, avoid=ball_xy)
    return ok, '' if ok else 'the drive failed'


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
