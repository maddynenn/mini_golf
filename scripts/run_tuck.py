#!/usr/bin/env python3
"""Tuck the club (raise it and turn it inside the robot: the pose to drive in)
from wherever the arm is, and report whether the arm is tucked before and after.

Needs the driver running (the navigation launch starts it):

    python3 ~/mini_golf/scripts/run_tuck.py

Exit code 0 if the arm ends up tucked.
"""
import sys
import time

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.manipulation import arm
from mini_golf.ros_utils import run_node


def describe(node):
    joints = arm.joint_positions(node)
    if joints is None:
        return 'unknown (no /joint_states yet)'
    pose = {k: round(joints[k], 3) for k in ('joint_lift', 'wrist_extension', 'joint_wrist_yaw')
            if k in joints}
    return f'tucked={arm.is_tucked_pose(joints)} stowed={arm.is_stowed_pose(joints)} {pose}'


def tuck_test(node):
    log = node.get_logger()
    log.info(f'Before: {describe(node)}')
    arm.tuck(node)
    time.sleep(0.5)
    log.info(f'After:  {describe(node)}')
    return arm.is_tucked(node)


if __name__ == '__main__':
    sys.exit(0 if run_node('tuck_test', tuck_test) else 1)
