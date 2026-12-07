#!/usr/bin/env python3
"""Play the hole (G5): strokes until the ball touches the pin.

Needs the navigation launch (on the real course, the start pose set in RViz;
in the test room with test_room_driver: nav2, launch with use_map:=false) and
the head camera (ros2 launch stretch_core d435i_low_resolution.launch.py).
Give the robot the club first (scripts/give_club.py), or use --startup.

    python3 ~/mini_golf/scripts/play.py                       # the pin from course.yaml
    python3 ~/mini_golf/scripts/play.py --target 2.5 0.0      # the pin here (world frame)
    python3 ~/mini_golf/scripts/play.py --ball 1.5 -0.7       # a rough first ball position
    python3 ~/mini_golf/scripts/play.py --one-stroke          # just the first stroke
    python3 ~/mini_golf/scripts/play.py --max-strokes 6 --no-ask

Each stroke (game/stroke.py) finds the ball (from where the last one went after
the first), the pin, chooses the shot, drives, lines up, checks, swings, follows
the ball and judges it. Between strokes it asks for help when the ball is stuck
or lost, or strokes keep failing (game/play.py), and on the course re-checks
localization. It ends with `Game over: HIT after N stroke(s)` (or STOPPED /
MAX STROKES and why). Everything is logged in output/games/<time>_game/:
game.json (every stroke, step by step), log.txt, trace.csv, pictures, the
obstacle maps. --startup homes and stows first and opens the claw to take the
club (only with no club in the gripper).
"""
import argparse
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import course
from mini_golf.game.play import play_game
from mini_golf.game.record import GameRecord
from mini_golf.ros_utils import run_node


def run(node, target, ball, driver, ask, max_strokes, startup, one_stroke, argv):
    rec = GameRecord('game', note=' '.join(argv))
    rec.capture_logs(node)
    with rec.guard():
        if driver is not None:
            course.TEST_ROOM_DRIVER = driver
        rec.start_trace(node, course.world_frame())
        g = play_game(node, rec, target=target, given_ball=ball, ask=ask, max_strokes=max_strokes,
                      startup=startup, one_stroke=one_stroke)
        return g.result == 'hit'


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Play the hole.')
    p.add_argument('--target', nargs=2, type=float, metavar=('X', 'Y'), help='the pin (default course.yaml)')
    p.add_argument('--ball', nargs=2, type=float, metavar=('X', 'Y'), help='a rough first ball position')
    p.add_argument('--driver', choices=course.TEST_ROOM_DRIVERS, help="override course.yaml's test_room_driver")
    p.add_argument('--no-ask', action='store_true', help="don't ask the person (stop instead)")
    p.add_argument('--max-strokes', type=int, help='stop after this many strokes')
    p.add_argument('--startup', action='store_true', help='home, stow and take the club first')
    p.add_argument('--one-stroke', action='store_true', help='only the first stroke')
    a = p.parse_args()
    sys.exit(0 if run_node('mini_golf', run, tuple(a.target) if a.target else None,
                           tuple(a.ball) if a.ball else None, a.driver, not a.no_ask, a.max_strokes,
                           a.startup, a.one_stroke, sys.argv[1:]) else 1)
