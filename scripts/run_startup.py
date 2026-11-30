#!/usr/bin/env python3
"""Run only the startup: home, stow, claw open/close, arm up, club inside.

Needs only the driver running.

    python3 ~/mini_golf/scripts/run_startup.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.manipulation import startup
from mini_golf.ros_utils import run_node

if __name__ == '__main__':
    run_node('startup_test', startup.run)
