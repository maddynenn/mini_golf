#!/usr/bin/env python3
"""One stroke, end to end (G4): find the ball and the pin, choose the shot (G3),
drive and line up, check, swing, follow the ball and judge whether it touched
the pin. Then stop (the game loop, G5, repeats this).

Needs the navigation launch (in the test room with test_room_driver: nav2,
launch with use_map:=false) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py).

    python3 ~/mini_golf/scripts/run_stroke.py --target 2.5 0.0          # the ball in view, the pin there
    python3 ~/mini_golf/scripts/run_stroke.py --target 2.5 0.0 --ball 1.5 -0.7   # a rough ball position
    python3 ~/mini_golf/scripts/run_stroke.py --target 2.5 0.0 --hint 2.0 0.5    # look for it there first
    python3 ~/mini_golf/scripts/run_stroke.py --target 2.5 0.0 --dry-run         # line up, don't swing

--target X Y: the pin (world frame: odom in the test room, from where the
driver started; default course.yaml). --ball: a rough ball position (checked
with the camera, within 40 cm). --hint: where the ball should be, as after a
shot (searched for from there, driving to a viewing spot if needed). Without
either, the one ball-like thing in view is the ball (it stops if there are
several). --no-ask: don't ask the person (a stuck ball, an unclear hit).

The log ends with `Stroke 1: HIT / MISS / UNSURE / STUCK / NOT FOUND / FAILED
(reason)` and, for the next stroke, where the ball is. Everything is saved in
output/games/<time>_stroke/: game.json (every step: the pin, the ball, the
plan's top shots, the drive, every look of the approach, the swing, the track,
the judgement), log.txt, trace.csv, pictures (the pin, the ball, the plan on the
obstacle map, every look, after the shot) and the obstacle map.
"""
import argparse
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import course, stroke
from mini_golf.game.record import GameRecord
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, ball_search
from mini_golf.ros_utils import run_node


def run(node, target, given_ball, hint, driver, ask, dry_run, use_pin, argv):
    rec = GameRecord('stroke', note=' '.join(argv))
    rec.capture_logs(node)
    log = node.get_logger()
    with rec.guard():
        ball_detector.setup(node)
        goal.setup(node)
        if driver is not None:
            course.TEST_ROOM_DRIVER = driver
        frame = course.world_frame()
        rec.start_trace(node, frame)
        if target is None:
            target = course.target_position(None if course.USE_MAP else goal.world_pose(node, frame))
        h = None if hint is None else ball_search.Hint(hint, None, ball_search.MIN_SPREAD)
        r = stroke.play_stroke(node, target, frame, rec, hint=h, given_ball=given_ball, ask=ask,
                               swing_shot=not dry_run, use_pin=use_pin)
        where = '' if r.ball is None else f'; the ball is now at ({r.ball[0]:.2f}, {r.ball[1]:.2f}) in {frame}'
        log.info(f'Result: {r.result}{where}')
        rec.finish(result=r.result, reason=r.reason, ball=r.ball)
        return r.result in ('hit', 'miss', 'unsure', 'lined up')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Play one stroke.')
    p.add_argument('--target', nargs=2, type=float, metavar=('X', 'Y'), help='the pin (default course.yaml)')
    p.add_argument('--ball', nargs=2, type=float, metavar=('X', 'Y'), help='a rough ball position')
    p.add_argument('--hint', nargs=2, type=float, metavar=('X', 'Y'), help='where the ball should be')
    p.add_argument('--driver', choices=course.TEST_ROOM_DRIVERS, help="override course.yaml's test_room_driver")
    p.add_argument('--no-ask', action='store_true', help="don't ask the person anything")
    p.add_argument('--dry-run', action='store_true', help='line up but do not swing')
    p.add_argument('--no-pin', action='store_true', help="there's no pin at the target")
    a = p.parse_args()
    sys.exit(0 if run_node('stroke', run, tuple(a.target) if a.target else None,
                           tuple(a.ball) if a.ball else None, tuple(a.hint) if a.hint else None,
                           a.driver, not a.no_ask, a.dry_run, not a.no_pin, sys.argv[1:]) else 1)
