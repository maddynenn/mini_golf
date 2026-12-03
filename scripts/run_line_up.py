#!/usr/bin/env python3
"""Line-up test: find the ball, then drive beside it facing the target. No startup
routine and no swing.

Needs the navigation launch running and the head camera (and, on the real
course, the start pose set in RViz):

    python3 ~/mini_golf/scripts/run_line_up.py

Skip detection and use a ball position you give (map frame, m, e.g. one read
with RViz "Publish Point"; odom frame in test mode):

    python3 ~/mini_golf/scripts/run_line_up.py --ball 28.5 10.8

The target is set in config/course.yaml; the robot stops beside the ball, facing
the target, with the ball where the club head passes
(see shot.shot_pose).
"""
import argparse
import math

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import course, shot
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, ball_search
from mini_golf.ros_utils import run_node


def line_up(node, given_ball=None):
    goal.setup(node)
    log = node.get_logger()
    frame = course.world_frame()
    ball_detector.FLOOR_FRAME = frame
    if course.USE_MAP:
        target = course.target_position()
    else:   # test mode (course.yaml use_map: false): everything in odom
        target = course.target_position(goal.world_pose(node, frame))
        log.info(f'test mode: target at ({target[0]:.2f}, {target[1]:.2f}) in odom')

    if given_ball is not None:
        ball = given_ball
        log.info(f'Using the given ball position ({ball[0]:.2f}, {ball[1]:.2f})')
    else:
        ball_detector.setup(node)
        node.stow_the_robot()            # arm in before the head sweep and driving
        ball = ball_search.scan_for_ball(node)
        ball_detector.save_debug_images(node)
        log.info(f'Detection result: ball = {ball}')
        if ball is None:
            log.error('No ball found, not moving')
            return False

    ok = shot.line_up(node, ball, target)

    pose = goal.world_pose(node, frame)
    if pose is not None:
        x, y, yaw = pose
        to_target = math.atan2(target[1] - y, target[0] - x)
        off = math.degrees((to_target - yaw + math.pi) % (2 * math.pi) - math.pi)
        log.info(f'{"Lined up" if ok else "FAILED to line up"}: robot at ({x:.2f}, {y:.2f}, '
                 f'{yaw:.2f}), {math.hypot(ball[0] - x, ball[1] - y):.2f} m from the ball, '
                 f'heading {off:+.0f} deg off pointing at the target')
    return ok


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Find the ball and line up beside it (no swing).')
    p.add_argument('--ball', nargs=2, type=float, metavar=('X', 'Y'),
                   help='skip detection: ball position (m), in the map frame, or odom in '
                        'test mode (course.yaml use_map: false)')
    a = p.parse_args()
    run_node('line_up_test', line_up, tuple(a.ball) if a.ball else None)
