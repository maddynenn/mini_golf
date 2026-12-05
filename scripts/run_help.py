#!/usr/bin/env python3
"""Test asking for help: the robot makes itself safe (base stopped, club tucked),
logs HELP NEEDED and waits for a key press in this terminal.

Needs the driver running (the navigation launch starts it):

    python3 ~/mini_golf/scripts/run_help.py               # wait for Enter
    python3 ~/mini_golf/scripts/run_help.py --choices y n # wait for y or n
"""
import argparse

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import help
from mini_golf.ros_utils import run_node


def help_test(node, choices):
    answer = help.ask_for_help(node, 'this is a test: nothing is wrong', choices or None)
    node.get_logger().info(f'Answer: {answer!r}')
    return answer is not None


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Test the help prompt.')
    p.add_argument('--choices', nargs='*', default=[], help='allowed answers, e.g. y n')
    a = p.parse_args()
    run_node('help_test', help_test, a.choices)
