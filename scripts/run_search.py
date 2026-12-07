#!/usr/bin/env python3
"""Ball search from a hint (P6, with N3's viewing spots): find the ball, starting
where it should be.

Needs the navigation launch and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py).

    python3 ~/mini_golf/scripts/run_search.py --hint 2.0 -0.5
    python3 ~/mini_golf/scripts/run_search.py --hint 3.0 0.0 --last 1.8 0.1   # lost on the way
    python3 ~/mini_golf/scripts/run_search.py --hint 3.0 0.0 --no-drive --no-ask
    python3 ~/mini_golf/scripts/run_search.py --hint 3.0 0.0 --driver nav2    # test room, Nav2 drives

--hint X Y: where the ball should be (course.world_frame(): odom in the test
room, with the robot's start as the origin). --last X Y: where it was last
seen (default: not seen). --spread S: how far from the hint it may be (m,
default from the distance between the two, at least 0.3).

It looks at the hint and round it (only what it can see from here: within
3.5 m, and not behind anything on the obstacle map it builds from the lidar);
if none of that is in view, it drives to a viewing spot and looks again; then
the full head sweep (turning the base round); then it asks you to put the ball
in view. The log ends with `Found the ball at (...) (how: hint / viewpoint /
sweep / help)` or `Ball NOT found`. R2: put the ball near the hint, away from
it, and behind a box (hint where it is).
The run is logged in output/games/<time>_search/.
"""
import argparse

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import course, record
from mini_golf.game.record import GameRecord
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, ball_search
from mini_golf.ros_utils import run_node


def search(node, hint_xy, last, spread, drive, sweep, ask, driver, pin):
    log = node.get_logger()
    ball_detector.setup(node)
    goal.setup(node)
    if driver is not None:
        course.TEST_ROOM_DRIVER = driver
    frame = course.world_frame()
    if spread is None:
        d = 0.0 if last is None else ((hint_xy[0] - last[0]) ** 2 + (hint_xy[1] - last[1]) ** 2) ** 0.5
        spread = max(ball_search.MIN_SPREAD, ball_search.SPREAD_PER_M * d)
    hint = ball_search.Hint(hint_xy, last, spread)
    exclude = [] if pin is None else [ball_detector.pin_exclusion(pin[0], pin[1], course.TARGET_SHAPE)]
    rec = GameRecord('search')
    rec.capture_logs(node)                       # log.txt, trace.csv: see game/record.py
    log = node.get_logger()
    rec.start_trace(node, frame)
    rec.stroke(hint=hint, robot=goal.world_pose(node, frame), frame=frame)
    r = ball_search.find_ball_from_hint(node, hint, frame, exclude, drive=drive, sweep=sweep, ask=ask)
    rec.update(result=r, robot_after=goal.world_pose(node, frame))
    if r.ball is None:
        log.error(f'Ball NOT found ({r.looked} places looked at near the hint'
                  f'{"" if r.drove is None else ", after driving to a viewing spot"})')
        rec.finish(result='not found')
        return False
    log.info(f'Found the ball at ({r.ball[0]:.2f}, {r.ball[1]:.2f}) in {frame} (how: {r.how}; '
             f'{r.looked} places looked at near the hint'
             f'{"" if r.drove is None else f", drove to ({r.drove[0]:.2f}, {r.drove[1]:.2f})"})')
    rec.finish(result='found', how=r.how)
    return True


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Find the ball from a hint.')
    p.add_argument('--hint', nargs=2, type=float, required=True, metavar=('X', 'Y'),
                   help='where the ball should be (world frame)')
    p.add_argument('--last', nargs=2, type=float, metavar=('X', 'Y'), help='where it was last seen')
    p.add_argument('--spread', type=float, help='m from the hint it may be')
    p.add_argument('--no-drive', action='store_true', help="don't drive to a viewing spot")
    p.add_argument('--no-sweep', action='store_true', help="don't do the full sweep")
    p.add_argument('--no-ask', action='store_true', help="don't ask for help at the end")
    p.add_argument('--driver', choices=course.TEST_ROOM_DRIVERS,
                   help="test room: override course.yaml's test_room_driver")
    p.add_argument('--pin', nargs=2, type=float, metavar=('X', 'Y'),
                   help="the pin's position, to ignore its white pixels")
    a = p.parse_args()
    with record.guard_last():                    # an error or Ctrl-C goes into the log too
        run_node('search_test', search, tuple(a.hint), tuple(a.last) if a.last else None, a.spread,
             not a.no_drive, not a.no_sweep, not a.no_ask, a.driver, tuple(a.pin) if a.pin else None)
