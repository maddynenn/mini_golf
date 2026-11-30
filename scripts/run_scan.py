#!/usr/bin/env python3
"""Look around with the head camera (turning the base if needed) until the ball is found.

Needs the navigation launch and the head camera running; stow the arm first.

    python3 ~/mini_golf/scripts/run_scan.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, ball_search
from mini_golf.ros_utils import run_node


def scan(node):
    ball_detector.setup(node)
    goal.setup(node)
    ball = ball_search.scan_for_ball(node)
    if ball is None:
        node.get_logger().error('Ball not found')
    else:
        node.get_logger().info(f'Ball found at ({ball[0]:.2f}, {ball[1]:.2f}) '
                               f'in {ball_detector.FLOOR_FRAME}')


if __name__ == '__main__':
    run_node('scan_test', scan)
