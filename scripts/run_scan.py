#!/usr/bin/env python3
"""Look around with the head camera (turning the base if needed) until the ball is found.

Needs the navigation launch and the head camera running; stow the arm first.

    python3 ~/mini_golf/scripts/run_scan.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)
import rclpy
import hello_helpers.hello_misc as hm

from mini_golf.game import shot as moving
from mini_golf.perception import ball_detector as detection
from mini_golf.perception.ball_search import scan_for_ball


class ScanTest(hm.HelloNode):
    """Scan for the ball and print where it is."""

    def __init__(self):
        hm.HelloNode.__init__(self)

    def main(self):
        hm.HelloNode.main(self, 'scan_test', 'scan_test', wait_for_first_pointcloud=False)
        detection.setup(self)
        moving.setup(self)
        ball = scan_for_ball(self)
        if ball is None:
            self.get_logger().error('Ball not found')
        else:
            self.get_logger().info(f'Ball found at ({ball[0]:.2f}, {ball[1]:.2f}) '
                                   f'in {detection.FLOOR_FRAME}')
        rclpy.shutdown()


if __name__ == '__main__':
    ScanTest().main()
