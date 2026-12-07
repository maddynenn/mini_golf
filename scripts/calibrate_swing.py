#!/usr/bin/env python3
"""Calibrate the swing: how far the ball rolls, and how straight, at each
downswing speed. Writes config/swing_calibration.yaml (game/shot_model.py).

Needs the navigation launch (driver, TF) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py), open floor in front
of the robot (a few metres), the club in the gripper and a ball. The robot
doesn't drive.

    python3 ~/mini_golf/scripts/calibrate_swing.py --speeds 1 1.5 2 2.5 --repeats 3
    python3 ~/mini_golf/scripts/calibrate_swing.py --fit-only output/calibration/swings_<time>.csv
    python3 ~/mini_golf/scripts/calibrate_swing.py --fit-only swings_<time>.csv --skip 8 12   # leave out bad shots

For each shot:
1. The robot hides the spot where the club head hits (on the robot's right
   side, swing.CLUB_HEAD_AT_IMPACT) from the camera. So you place the ball BALL_AHEAD (20 cm)
   in front of it (+x, towards the robot's front), where the camera can see it;
   the camera tells you how far to move it until it is within 2 cm. Then you
   slide it straight back 20 cm onto the hit spot (a ruler helps), and the shot
   starts from there (the camera's position minus the 20 cm; the tracker picks the
   ball up once it rolls into view). --ahead 0 = place it on the hit spot directly.
2. The head is aimed ahead along the shot, the club swings at the speed, and the
   head follows the ball until it stops (the club stays down meanwhile, then tucks).
3. The shot is added to output/calibration/swings_<time>.csv (and its track),
   and to the log in output/games/<time>_calibration/ (scripts/show_game.py).

At the end (or with --fit-only, from saved CSVs, no robot needed), the model is
fitted from the shots that were seen stopping, printed, and saved to
config/swing_calibration.yaml unless --no-save. Re-run on each new floor surface.
"""
import argparse
import math
import os
import time

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf import paths
from mini_golf.game import shot_model
from mini_golf.game.record import GameRecord
from mini_golf.game.help import prompt
from mini_golf.manipulation import swing
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, head, tracker

PLACE_TOLERANCE = 0.02      # m, ball to club head before swinging
BALL_AHEAD = 0.20           # m, the ball is guided to this far in front (+x) of the club head,
                            # where the camera can see it, then slid back onto the club head
FRAME = 'odom'              # doesn't jump while the robot stands still


def placement_hint(ball, club_head):
    """What to tell the person: how to move the ball (base_link) onto the club head."""
    dx, dy = club_head[0] - ball[0], club_head[1] - ball[1]
    parts = []
    if abs(dx) > 0.005:
        parts.append(f'{abs(dx) * 100:.0f} cm {"forward" if dx > 0 else "back"}')
    if abs(dy) > 0.005:
        # the club head is on the robot's right side (y < 0): further out = more negative y
        parts.append(f'{abs(dy) * 100:.0f} cm {"further out" if dy < 0 else "closer in"}')
    return ', '.join(parts) or 'no change'


def guide_spot(club_head, ahead):
    """Where (base_link) the ball is guided to: ahead m in front (+x) of the club head."""
    return (club_head[0] + ahead, club_head[1])


def from_base_link(pose, xy):
    """(x, y) in base_link -> the frame pose (robot x, y, yaw) is in."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * xy[0] - s * xy[1], y + s * xy[0] + c * xy[1])


def place_ball(node, ahead=BALL_AHEAD):
    """Guide the person until the ball is at the club head. Returns the ball's
    (x, y) in base_link at the club head, or None if stopped.

    ahead > 0: the ball is guided to guide_spot() (in the camera's view), then the
    person slides it back ahead m onto the club head; the result is the last
    measurement minus ahead in x."""
    club_head = swing.CLUB_HEAD_AT_IMPACT
    spot = guide_spot(club_head, ahead)
    head.look_at(node, (spot[0], spot[1], 0.0), 'base_link')
    if ahead > 0:
        message = (f'Place the ball {abs(spot[1]):.2f} m out on the robot\'s right side, '
                   f'{ahead * 100:.0f} cm in front of where the club head hits '
                   f'(about {spot[0] * 100:.0f} cm ahead of the middle of the base)')
    else:
        message = (f'Place the ball where the club head hits: {abs(club_head[1]):.2f} m out on the '
                   "robot's right side, level with the middle of the base")
    while True:
        answer = prompt(node, message + ' (or type s to stop)')
        if answer is None or answer == 's':
            return None
        m = ball_detector.measure_ball(node, frame='base_link', n=5)
        if m is None:
            message = 'Ball not seen: put it near the club head'
            continue
        off = math.hypot(m.x - spot[0], m.y - spot[1])
        if off > PLACE_TOLERANCE:
            message = f'Ball is {off * 100:.0f} cm off: move it {placement_hint((m.x, m.y), spot)}'
            continue
        node.get_logger().info(f'Ball in place ({off * 100:.1f} cm from the spot)')
        if ahead <= 0:
            return (m.x, m.y)
        answer = prompt(node, f'Now slide the ball straight back {ahead * 100:.0f} cm (towards the '
                              "robot's back) onto where the club head hits, then step back "
                              '(or type s to stop)')
        if answer is None or answer == 's':
            return None
        return (m.x - ahead, m.y)


def one_shot(node, speed, csv_path, index, rec=None, ahead=BALL_AHEAD):
    log = node.get_logger()
    placed = place_ball(node, ahead)
    if placed is None:
        return None
    pose = goal.world_pose(node, FRAME)
    if pose is None:
        log.error('Lost the robot pose before the swing')
        return None
    if ahead > 0:
        start = from_base_link(pose, placed)       # hidden from the camera: where it was put
    else:
        m = ball_detector.measure_ball(node, frame=FRAME, n=5)
        if m is None:
            log.error('Lost the ball before the swing')
            return None
        start = (m.x, m.y)
    heading = pose[2]
    if rec is not None:
        rec.stroke(ball=start, stance=pose, speed=speed)
    result = swing.swing(
        node, speed=speed, measure=True,
        before_downswing=lambda: tracker.aim_before_swing(node, start, heading, FRAME),
        after_downswing=lambda: tracker.track_shot(node, start, FRAME,
                                                   decel=shot_model.MODEL.decel))
    track = result.after
    if not result.swung or track is None:
        return None
    impact = result.motion['speed_at'] if result.motion else None
    shot = shot_model.Shot(speed, start, heading, track.predicted_rest, track.points)
    track_file = f'{os.path.splitext(os.path.basename(csv_path))[0]}_{index:02d}_track.csv'
    shot_model.append_shot(csv_path, shot, track.status, impact, track_file)
    if rec is not None:
        rec.track(track)
        rec.update(status=track.status, rest=track.predicted_rest, motion=result.motion)
    d = math.hypot(track.predicted_rest[0] - start[0], track.predicted_rest[1] - start[1])
    angle = shot_model.wrap(math.atan2(track.predicted_rest[1] - start[1],
                                       track.predicted_rest[0] - start[0]) - heading)
    log.info(f'Shot {index}: speed {speed:.2f} rad/s (measured at impact '
             f'{"n/a" if impact is None else f"{impact:.2f}"}): {track.status}, {d:.2f} m, '
             f'{math.degrees(angle):+.1f} deg from straight ahead')
    return shot


def report_and_save(log, csv_paths, save, rec=None, skip=()):
    shots = [s for p in csv_paths for s, _, _ in shot_model.read_shots(p, skip=skip)]
    try:
        model = shot_model.fit(shots)
    except ValueError as e:
        log.error(f'Nothing to fit: {e}')
        if rec is not None:
            rec.finish(result='nothing to fit')
        return False
    log.info(f'Fit from {model.shots} shots: distance = {model.k:.3f} * speed^{model.power:.2f} '
             f'(up to {model.max_distance:.2f} m at {model.max_speed:.2f} rad/s), deceleration '
             f'{model.decel:.2f} m/s^2, direction {math.degrees(model.direction_bias):+.1f} '
             f'+/- {math.degrees(model.direction_sd):.1f} deg, distance +/- '
             f'{model.distance_sd * 100:.0f} %')
    if model.table:
        log.info('Distance by speed (used instead of the power law): ' +
                 ', '.join(f'{sp:.1f} rad/s {d:.2f} m' for sp, d in model.table))
    if save:
        shot_model.save(model, note=f'{model.shots} shots')
        log.info(f'Saved {paths.SWING_CALIBRATION_FILE}')
    if rec is not None:
        rec.finish(result='fitted', model=model.as_dict(), saved=save)
    return True


def calibrate(node, speeds, repeats, save, ahead=BALL_AHEAD):
    log = node.get_logger()
    ball_detector.setup(node)
    goal.setup(node)
    os.makedirs(paths.CALIBRATION_DIR, exist_ok=True)
    csv_path = os.path.join(paths.CALIBRATION_DIR, f'swings_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    rec = GameRecord('calibration', note=f'speeds {speeds} x {repeats}')
    index = 0
    for speed in speeds:
        for _ in range(repeats):
            index += 1
            if one_shot(node, speed, csv_path, index, rec, ahead) is None:
                log.warn('Stopping the calibration')
                if not os.path.exists(csv_path):
                    rec.finish(result='stopped, no shots')
                    return False
                return report_and_save(log, [csv_path], save, rec)
    log.info(f'Shots saved to {csv_path}; log in {rec.dir}')
    return report_and_save(log, [csv_path], save, rec)


class PrintLog:
    info = warn = error = staticmethod(print)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Calibrate swing speed against roll distance.')
    p.add_argument('--speeds', nargs='+', type=float, default=[1.0, 1.5, 2.0, 2.5],
                   help='downswing speeds to try (rad/s)')
    p.add_argument('--repeats', type=int, default=3, help='shots per speed')
    p.add_argument('--fit-only', nargs='+', metavar='CSV', help='just fit saved shots (no robot)')
    p.add_argument('--skip', nargs='+', type=int, default=[], metavar='N',
                   help='with --fit-only: leave out these shots (1 = the first row of each CSV)')
    p.add_argument('--ahead', type=float, default=BALL_AHEAD,
                   help=f'm in front (+x) of the club head the ball is guided to, then slid back '
                        f'from; default {BALL_AHEAD}; 0 = guide it onto the club head directly')
    p.add_argument('--no-save', action='store_true', help="don't write config/swing_calibration.yaml")
    a = p.parse_args()
    if a.fit_only:
        a.fit_only = [paths.resolve(x) for x in a.fit_only]
        raise SystemExit(0 if report_and_save(PrintLog, a.fit_only, not a.no_save,
                                              skip=set(a.skip)) else 1)
    from mini_golf.ros_utils import run_node
    run_node('calibrate_swing', calibrate, a.speeds, a.repeats, not a.no_save, a.ahead)
