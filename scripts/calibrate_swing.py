#!/usr/bin/env python3
"""Calibrate the swing: how far the ball rolls, and how straight, at each
downswing speed. Writes config/swing_calibration.yaml (game/shot_model.py).

Needs the navigation launch (driver, TF) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py), open floor in front
of the robot (a few metres), the club in the gripper and a ball. The robot
doesn't drive.

    python3 ~/mini_golf/scripts/calibrate_swing.py --speeds 1 1.5 2 2.5 --repeats 3
    python3 ~/mini_golf/scripts/calibrate_swing.py --fit-only output/calibration/swings_<time>.csv

For each shot:
1. You are asked to place the ball where the club head hits (on the robot's
   right side, ~0.95 m out). The camera checks it and tells you how far to move
   it until it is within 2 cm.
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


def place_ball(node):
    """Guide the person until the ball is at the club head. True when it is."""
    club_head = swing.CLUB_HEAD_AT_IMPACT
    head.look_at(node, (club_head[0], club_head[1], 0.0), 'base_link')
    message = (f'Place the ball where the club head hits: {abs(club_head[1]):.2f} m out on the '
               "robot's right side, level with the middle of the base")
    while True:
        answer = prompt(node, message + ' (or type s to stop)')
        if answer is None or answer == 's':
            return False
        m = ball_detector.measure_ball(node, frame='base_link', n=5)
        if m is None:
            message = 'Ball not seen: put it near the club head'
            continue
        off = math.hypot(m.x - club_head[0], m.y - club_head[1])
        if off <= PLACE_TOLERANCE:
            node.get_logger().info(f'Ball in place ({off * 100:.1f} cm from the club head)')
            return True
        message = f'Ball is {off * 100:.0f} cm off: move it {placement_hint((m.x, m.y), club_head)}'


def one_shot(node, speed, csv_path, index, rec=None):
    log = node.get_logger()
    if not place_ball(node):
        return None
    m = ball_detector.measure_ball(node, frame=FRAME, n=5)
    pose = goal.world_pose(node, FRAME)
    if m is None or pose is None:
        log.error('Lost the ball or the robot pose before the swing')
        return None
    start, heading = (m.x, m.y), pose[2]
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


def report_and_save(log, csv_paths, save, rec=None):
    shots = [s for p in csv_paths for s, _, _ in shot_model.read_shots(p)]
    try:
        model = shot_model.fit(shots)
    except ValueError as e:
        log.error(f'Nothing to fit: {e}')
        if rec is not None:
            rec.finish(result='nothing to fit')
        return False
    log.info(f'Fit from {model.shots} shots: distance = {model.k:.3f} * speed^2 '
             f'(up to {model.max_distance:.2f} m at {model.max_speed:.2f} rad/s), deceleration '
             f'{model.decel:.2f} m/s^2, direction {math.degrees(model.direction_bias):+.1f} '
             f'+/- {math.degrees(model.direction_sd):.1f} deg, distance +/- '
             f'{model.distance_sd * 100:.0f} %')
    if save:
        shot_model.save(model, note=f'{model.shots} shots')
        log.info(f'Saved {paths.SWING_CALIBRATION_FILE}')
    if rec is not None:
        rec.finish(result='fitted', model=model.as_dict(), saved=save)
    return True


def calibrate(node, speeds, repeats, save):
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
            if one_shot(node, speed, csv_path, index, rec) is None:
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
    p.add_argument('--no-save', action='store_true', help="don't write config/swing_calibration.yaml")
    a = p.parse_args()
    if a.fit_only:
        raise SystemExit(0 if report_and_save(PrintLog, a.fit_only, not a.no_save) else 1)
    from mini_golf.ros_utils import run_node
    run_node('calibrate_swing', calibrate, a.speeds, a.repeats, not a.no_save)
