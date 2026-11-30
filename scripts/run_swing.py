#!/usr/bin/env python3
"""Run only the swing, for tuning. The robot should already be next to the ball.

    python3 ~/mini_golf/scripts/run_swing.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)
import hello_helpers.hello_misc as hm

from mini_golf.manipulation.swing import swing


class SwingTest(hm.HelloNode):
    """Run only the swing, for tuning."""

    def __init__(self):
        hm.HelloNode.__init__(self)

    def main(self):
        hm.HelloNode.main(self, 'swing_test', 'swing_test', wait_for_first_pointcloud=False)
        swing(self)
        self.get_logger().info('Swing done')


if __name__ == '__main__':
    node = SwingTest()
    node.main()
