#!/usr/bin/env python3
"""Run only the startup: home, stow, claw open/close, arm up, club inside.

Needs only the driver running.

    python3 ~/mini_golf/scripts/run_startup.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)
import rclpy
import hello_helpers.hello_misc as hm

from mini_golf.manipulation.startup import run


class StartupTest(hm.HelloNode):
    """Run only the startup part, for testing."""

    def __init__(self):
        hm.HelloNode.__init__(self)

    def main(self):
        hm.HelloNode.main(self, 'startup_test', 'startup_test', wait_for_first_pointcloud=False)
        run(self)
        rclpy.shutdown()


if __name__ == '__main__':
    StartupTest().main()
