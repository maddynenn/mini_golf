#!/usr/bin/env python3
"""Run only the swing, for tuning. The robot should already be next to the ball.

    python3 ~/mini_golf/scripts/run_swing.py
    python3 ~/mini_golf/scripts/run_swing.py --stop-before-downswing

The swing starts from the tucked pose (it tucks first if needed): the arm
extends, the club turns to the backswing side while high, lowers to swing
height, swings through, then rises and tucks again.

--stop-before-downswing stops with the club lowered at the backswing side and
waits for Enter, then raises and tucks the club without hitting: use it to check
the club clears the ball, the base and the basket.
"""
import argparse

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.manipulation import swing
from mini_golf.ros_utils import run_node


def wait_then_call_off():
    input('Club lowered at the backswing side. Check it clears the ball, base and '
          'basket, then press Enter to raise and tuck it (no hit)... ')
    return False


def swing_once(node, stop_before_downswing=False):
    swung = swing.swing(node, check=wait_then_call_off if stop_before_downswing else None)
    node.get_logger().info('Swing done' if swung else 'Swing called off, club tucked')
    return True


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Run only the swing.')
    p.add_argument('--stop-before-downswing', action='store_true',
                   help='lower the club, wait for Enter, then tuck without hitting')
    a = p.parse_args()
    run_node('swing_test', swing_once, a.stop_before_downswing)
