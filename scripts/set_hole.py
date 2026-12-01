#!/usr/bin/env python3
"""Set the hole by clicking it in RViz: each "Publish Point" click is saved to
config/course.yaml, no copying numbers by hand.

Needs the navigation launch running (RViz and the map):

    python3 ~/mini_golf/scripts/set_hole.py          # every click updates the hole; Ctrl-C to stop
    python3 ~/mini_golf/scripts/set_hole.py --once   # save the first click, then exit

Then (re)start play.py / run_line_up.py: they read the hole when they start.
Only clicks in the map frame are saved.
"""
import argparse

import _paths  # noqa: F401  (makes mini_golf importable)

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node

from mini_golf import paths
from mini_golf.game import course

CLICK_TOPIC = '/clicked_point'   # RViz "Publish Point"


class SetHole(Node):
    def __init__(self, once):
        super().__init__('set_hole')
        self.once = once
        self.done = False
        self.create_subscription(PointStamped, CLICK_TOPIC, self.on_click, 10)
        hx, hy = course.HOLE
        self.get_logger().info(f'Current hole: ({hx:.3f}, {hy:.3f}). In RViz click '
                               f'"Publish Point", then click the hole on the map.')

    def on_click(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().warn(f'Ignoring click in frame {msg.header.frame_id!r}: '
                                   'set RViz\'s Fixed Frame to "map"')
            return
        x, y = msg.point.x, msg.point.y
        course.save_hole(x, y)
        self.get_logger().info(f'Hole set to ({x:.3f}, {y:.3f}) in {paths.COURSE_FILE}')
        if self.once:
            self.done = True


def main():
    p = argparse.ArgumentParser(description='Save RViz "Publish Point" clicks as the hole.')
    p.add_argument('--once', action='store_true', help='exit after the first click')
    a = p.parse_args()
    rclpy.init()
    node = SetHole(a.once)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
