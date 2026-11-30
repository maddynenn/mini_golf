#!/usr/bin/env python3
"""Drive the robot to (x, y, yaw) in the map frame with Nav2.

Needs launch/mini_golf_nav.launch.py running and the start pose set in RViz.

    python3 ~/mini_golf/scripts/go_to_goal.py X Y YAW     (m, m, rad)

Exit code 0 = goal reached, 1 = failed. Ctrl-C cancels the goal.
"""
import sys

import _paths  # noqa: F401  (makes mini_golf importable)
import rclpy
import hello_helpers.hello_misc as hm

from mini_golf.navigation.goal import go_to, setup


class GoToGoal(hm.HelloNode):
    def main(self, x, y, yaw):
        hm.HelloNode.main(self, 'go_to_goal', 'go_to_goal', wait_for_first_pointcloud=False)
        setup(self)
        ok = go_to(self, x, y, yaw)
        self.get_logger().info('Reached goal' if ok else 'FAILED to reach goal')
        rclpy.shutdown()
        return ok


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit('usage: go_to_goal.py X Y YAW   (map frame: m, m, rad)')
    x, y, yaw = (float(a) for a in sys.argv[1:])
    sys.exit(0 if GoToGoal().main(x, y, yaw) else 1)
