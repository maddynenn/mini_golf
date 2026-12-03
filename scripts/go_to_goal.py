#!/usr/bin/env python3
"""Drive the robot to (x, y, yaw) in the map frame with Nav2.

Needs launch/mini_golf_nav.launch.py running and the start pose set in RViz.

    python3 ~/mini_golf/scripts/go_to_goal.py X Y YAW     (m, m, rad)

Exit code 0 = goal reached, 1 = failed. Ctrl-C cancels the goal.
"""
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.navigation import goal
from mini_golf.ros_utils import run_node


def go(node, x, y, yaw):
    goal.setup(node)
    ok = goal.go_to(node, x, y, yaw)
    node.get_logger().info('Reached goal' if ok else 'FAILED to reach goal')
    return ok


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit('usage: go_to_goal.py X Y YAW   (map frame: m, m, rad)')
    x, y, yaw = (float(a) for a in sys.argv[1:])
    sys.exit(0 if run_node('go_to_goal', go, x, y, yaw) else 1)
