#!/usr/bin/env python3
"""Give the robot the club: the arm rises to the tuck height, the gripper turns
outward and opens for 3 s (put the club in), then it closes and tucks the club.

Needs the driver running (the navigation launch starts it, or
ros2 launch stretch_core stretch_driver.launch.py):

    python3 ~/mini_golf/scripts/give_club.py
    python3 ~/mini_golf/scripts/give_club.py --open-time 5   # longer to put it in

Exit code 0 if the arm ends up tucked.
"""
import argparse
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.manipulation import startup
from mini_golf.ros_utils import run_node

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--open-time', type=float, default=startup.HAND_OVER_TIME,
                        help=f's the claw stays open (default {startup.HAND_OVER_TIME:.0f})')
    args = parser.parse_args()
    sys.exit(0 if run_node('give_club', startup.hand_over_club, args.open_time) else 1)
