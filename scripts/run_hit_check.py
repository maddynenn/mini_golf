#!/usr/bin/env python3
"""Hit judgement test (P5): the robot watches the pin while a person rolls the
ball at it by hand, and says whether the ball touched the pin.

Needs the navigation launch (driver, TF, lidar) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py). The robot doesn't drive.

    python3 ~/mini_golf/scripts/run_hit_check.py --pin 2.0 0.0         # 5 rolls
    python3 ~/mini_golf/scripts/run_hit_check.py --pin 2.0 0.0 --rolls 10 --no-ask

--pin X Y: where the pin stands, in --frame (default odom: with the robot just
started, x forward and y left of where it is). The pin is located with the
camera and lidar near there first (perception/target_detector.py).

For each roll: put the ball about 1 m from the pin, where the camera sees it,
and press Enter; the log says "roll the ball now": roll it at the pin, just
past it (about 5 cm), or well past it. The head follows the ball (ignoring the
pin's white pixels) until it stops or is lost, looks for it if it was lost,
and logs HIT, MISS or UNSURE with the reason. On UNSURE it asks you (y/n)
unless --no-ask. Then you type what really happened (y/n), for the score.
The run is logged in output/games/<time>_hit_check/ (scripts/show_game.py).
Pass: right in most cases; a false HIT is the worse mistake.
"""
import argparse
import math

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import course, hit, record
from mini_golf.game.help import prompt
from mini_golf.game.record import GameRecord
from mini_golf.game.stroke import learn_decoys
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, decoys, head, target_detector, tracker
from mini_golf.ros_utils import run_node


BALL_FROM_PIN = 1.0         # m, where the person puts the ball (towards the robot)
BALL_AREA_RADIUS = 0.5      # m round there: the ball nearest it (other white things are ignored)


def ball_area(robot, target, d=BALL_FROM_PIN):
    """(x, y) BALL_FROM_PIN short of the pin on the way from the robot, where the
    head looks for the ball before each roll."""
    if robot is None:
        return target
    dx, dy = robot[0] - target[0], robot[1] - target[1]
    L = math.hypot(dx, dy) or 1.0
    return (target[0] + dx / L * min(d, L), target[1] + dy / L * min(d, L))


def hit_check(node, pin, frame, rolls, ask):
    log = node.get_logger()
    ball_detector.setup(node)
    goal.setup(node)
    shape = course.TARGET_SHAPE
    head.look_at(node, (pin[0], pin[1], 0.1), frame)
    est = target_detector.measure_target(node, pin, shape, frame, n=5)
    target = (est.x, est.y)
    log.info(f'Pin at ({target[0]:.2f}, {target[1]:.2f}) in {frame} (from {est.source})')
    exclude = [target_detector.exclusion(target, shape)]
    rec = GameRecord('hit_check')
    rec.capture_logs(node)                       # log.txt, trace.csv: see game/record.py
    log = node.get_logger()
    rec.start_trace(node, frame)
    rec.event('pin', at=target, source=est.source)
    score = {'right': 0, 'wrong': 0, 'false hit': 0, 'unsure': 0}
    for k in range(rolls):
        if prompt(node, f'Roll {k + 1} of {rolls}: put the ball ~1 m from the pin, in view of the '
                        'camera (type s to stop)') == 's':
            break
        area = ball_area(goal.world_pose(node, frame), target)
        head.look_at(node, (*area, 0.0), frame)
        # the ball-like thing nearest where the ball was put (R4: tape elsewhere in view)
        m = ball_detector.measure_ball(node, frame=frame, n=5, exclude=exclude, near=area,
                                       near_radius=BALL_AREA_RADIUS)
        if m is None:
            log.warn('Ball not seen: put it where the camera can see it')
            continue
        start = (m.x, m.y)
        # anything else ball-like in view (tape, paper: R4's false rests) is never the ball
        learn_decoys(node, rec, ball_detector.ball_candidates(node, frame, n=3, exclude=exclude), start,
                     exclude, target)
        head.look_at(node, (start[0], start[1], hit.BALL_RADIUS), frame)
        rec.stroke(ball=start, target=target, how='by hand')
        log.warn('Tracking: roll the ball now')
        track = tracker.track_shot(node, start, frame, exclude, wait_for_motion=True,
                                   ignore=decoys.pin_slivers(node))
        rec.track(track)
        j = hit.check_hit(node, track, target, shape, frame, exclude, ask=ask,
                          slivers=decoys.pin_slivers(node))
        truth = prompt(node, f'Judged {j.result.upper()} ({j.reason}). Did it really touch the pin? '
                             'Type y or n', choices=['y', 'n'])
        rec.update(status=track.status, rest=track.predicted_rest, judged=j.result,
                   reason=j.reason, closest=j.closest, truth=truth)
        if j.result == 'unsure':
            score['unsure'] += 1
        elif truth in ('y', 'n'):
            right = (j.result == 'hit') == (truth == 'y')
            score['right' if right else 'wrong'] += 1
            if j.result == 'hit' and truth == 'n':
                score['false hit'] += 1
    log.info(f'Hit check: {score["right"]} right, {score["wrong"]} wrong ({score["false hit"]} '
             f'false hits), {score["unsure"]} unsure')
    rec.finish(result='done', **score)
    return score['false hit'] == 0


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Judge hand-rolled shots at the pin.')
    p.add_argument('--pin', nargs=2, type=float, required=True, metavar=('X', 'Y'),
                   help='where the pin stands, in --frame')
    p.add_argument('--frame', default='odom', help='frame for positions (default odom)')
    p.add_argument('--rolls', type=int, default=5, help='how many rolls (default 5)')
    p.add_argument('--no-ask', action='store_true', help="on UNSURE don't ask (just log it)")
    a = p.parse_args()
    with record.guard_last():                    # an error or Ctrl-C goes into the log too
        run_node('hit_check', hit_check, tuple(a.pin), a.frame, a.rolls, not a.no_ask)
