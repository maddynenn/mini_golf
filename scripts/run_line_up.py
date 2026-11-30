#!/usr/bin/env python3
"""Line-up test: find the ball, then drive behind it facing the hole. No startup
routine and no swing.

Needs the navigation launch running (start pose set in RViz) and the head camera:

    python3 ~/mini_golf/scripts/run_line_up.py

Skip detection and use a ball position you give (map frame, m), e.g. one read
with RViz "Publish Point":

    python3 ~/mini_golf/scripts/run_line_up.py --ball 28.5 10.8

The hole is set in config/course.yaml; the robot stops game/shot.py's
SHOT_DISTANCE behind the ball on the hole -> ball line (see shot.line_up_with_ball).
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

    hole = course.HOLE
    ok = shot.line_up_with_ball(node, ball, hole)

    pose = goal.map_pose(node)
    if pose is not None:
        x, y, yaw = pose
        to_hole = math.atan2(hole[1] - y, hole[0] - x)
        off = math.degrees((to_hole - yaw + math.pi) % (2 * math.pi) - math.pi)
        log.info(f'{"Lined up" if ok else "FAILED to line up"}: robot at ({x:.2f}, {y:.2f}, '
                 f'{yaw:.2f}), {math.hypot(ball[0] - x, ball[1] - y):.2f} m from the ball, '
                 f'heading {off:+.0f} deg off pointing at the hole')
    return ok


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Find the ball and line up behind it (no swing).')
    p.add_argument('--ball', nargs=2, type=float, metavar=('X', 'Y'),
                   help='skip detection: ball position in the map frame (m)')
    a = p.parse_args()
    run_node('line_up_test', line_up, tuple(a.ball) if a.ball else None)
