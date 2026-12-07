#!/usr/bin/env python3
"""Check that AMCL knows where the robot is, before playing.

Needs the navigation launch running. Run it after setting "2D Pose Estimate" in
RViz:

    python3 ~/mini_golf/scripts/check_localization.py

Exit code 0 = localized, 1 = set the pose again. play.py runs the same check
(navigation/localization.py) and won't start if it fails. Each run is logged in
output/games/<time>_localization/ (game.json: the report, the AMCL pose, the
result; log.txt).
"""
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

import rclpy
from rclpy.node import Node

from mini_golf.game.record import GameRecord
from mini_golf.navigation import localization


def _map_pose(node):
    """(x, y, yaw) of base_link in map, or None."""
    try:
        import math
        import tf2_ros
        from rclpy.time import Time
        buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(buf, node)
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.1)
            if buf.can_transform('map', 'base_link', Time()):
                t = buf.lookup_transform('map', 'base_link', Time()).transform
                q = t.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return (t.translation.x, t.translation.y, yaw)
    except Exception:
        pass
    return None


def main():
    rclpy.init()
    node = Node('check_localization')
    rec = GameRecord('localization', note=' '.join(sys.argv[1:]))
    rec.capture_logs(node)
    log = node.get_logger()
    with rec.guard():
        ok, report = localization.check(node, lambda: rclpy.spin_once(node, timeout_sec=0.1))
        for line in report:
            log.info(line)
        log.info('LOCALIZED' if ok else 'NOT LOCALIZED: set "2D Pose Estimate" in RViz again (click '
                 'where the robot really is, drag the way it faces), then rerun this')
        rec.event('localization', ok=ok, report=report, pose=_map_pose(node))
        rec.finish(result='localized' if ok else 'not localized')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
