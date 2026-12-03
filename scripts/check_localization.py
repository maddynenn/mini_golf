#!/usr/bin/env python3
"""Check that AMCL knows where the robot is, before playing.

Needs the navigation launch running. Run it after setting "2D Pose Estimate" in
RViz:

    python3 ~/mini_golf/scripts/check_localization.py

Exit code 0 = localized, 1 = set the pose again. play.py runs the same check
(navigation/localization.py) and won't start if it fails.
"""
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

import rclpy
from rclpy.node import Node

from mini_golf.navigation import localization


def main():
    rclpy.init()
    node = Node('check_localization')
    ok, report = localization.check(node, lambda: rclpy.spin_once(node, timeout_sec=0.1))
    for line in report:
        print(line)
    print('LOCALIZED' if ok else 'NOT LOCALIZED: set "2D Pose Estimate" in RViz again (click '
          'where the robot really is, drag the way it faces), then rerun this')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
