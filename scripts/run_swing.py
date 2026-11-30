#!/usr/bin/env python3
"""Run only the swing, for tuning. The robot should already be next to the ball.

    python3 ~/mini_golf/scripts/run_swing.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.manipulation import swing
from mini_golf.ros_utils import run_node


def swing_once(node):
    swing.swing(node)
    node.get_logger().info('Swing done')


if __name__ == '__main__':
    run_node('swing_test', swing_once)
