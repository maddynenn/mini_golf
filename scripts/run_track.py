#!/usr/bin/env python3
"""Track the ball as it rolls, and report where it stopped.

Needs the navigation launch (driver, TF) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py). The robot doesn't drive.

    python3 ~/mini_golf/scripts/run_track.py                    # a ball rolled by hand
    python3 ~/mini_golf/scripts/run_track.py --pin 2.0 0.3      # ignore the pin's white pixels
    python3 ~/mini_golf/scripts/run_track.py --swing [--speed S]   # hit it and track the shot

By hand (the default): the ball is found and measured where it lies, then the
log says "roll the ball now": roll it (slow, medium, fast) away from the robot.
The head follows it until it has been still for a second ("stopped"), or has
been out of sight long enough to have stopped ("lost": the log gives where it
was last seen and where it should have stopped).

--swing: the robot must be lined up beside the ball already (run_line_up.py).
The head is aimed ahead along the robot's heading, the club swings, and the
shot is tracked while the club stays down; then the club is tucked.

Positions are in --frame (default odom: it doesn't jump while the robot stands
still). Each track is saved as output/track/track_<time>.csv (t, x, y), and
the run is logged in output/games/<time>_track/ (scripts/show_game.py draws it).
"""
import argparse
import csv
import os
import time

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf import paths
from mini_golf.game import course
from mini_golf.game.record import GameRecord
from mini_golf.manipulation import swing
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, ball_search, head, tracker
from mini_golf.ros_utils import run_node

OUT_DIR = os.path.join(paths.OUTPUT_DIR, 'track')


def save(track, frame):
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f'track_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow([f'# status {track.status}, frame {frame}, predicted rest '
                    f'{track.predicted_rest[0]:.3f} {track.predicted_rest[1]:.3f}'])
        w.writerow(['t', 'x', 'y'])
        w.writerows([(f'{t:.3f}', f'{x:.4f}', f'{y:.4f}') for t, x, y in track.points])
    return path


def report(node, track, start, frame):
    log = node.get_logger()
    sp = tracker.speeds(track.points)
    rest = track.predicted_rest
    log.info(f'{track.status.upper()}: {len(track.points)} sightings in {track.duration:.1f} s, '
             f'fastest {max(sp) if sp else 0:.2f} m/s')
    log.info(f'Started at ({start[0]:.2f}, {start[1]:.2f}), last seen ({track.last_seen[0]:.2f}, '
             f'{track.last_seen[1]:.2f}), {"stopped" if track.status == "stopped" else "should have stopped"} '
             f'at ({rest[0]:.2f}, {rest[1]:.2f}) in {frame}')
    log.info(f'Saved {save(track, frame)}')


def find_start(node, frame, exclude):
    m = ball_detector.measure_ball(node, frame=frame, n=5, exclude=exclude)
    if m is None:
        node.get_logger().info('Ball not in view: searching')
        ball_detector.FLOOR_FRAME = frame
        found = ball_search.scan_for_ball(node)
        if found is None:
            return None
        m = ball_detector.measure_ball(node, frame=frame, n=5, exclude=exclude)
        if m is None:
            return None
    return (m.x, m.y)


def track_test(node, frame, pin, do_swing, speed):
    log = node.get_logger()
    ball_detector.setup(node)
    goal.setup(node)
    exclude = [] if pin is None else [ball_detector.pin_exclusion(pin[0], pin[1], course.TARGET_SHAPE)]
    start = find_start(node, frame, exclude)
    if start is None:
        log.error('Ball not found')
        return False
    head.look_at(node, (start[0], start[1], ball_detector.BALL_RADIUS), frame)
    rec = GameRecord('track')
    rec.stroke(ball=start, frame=frame, how='swing' if do_swing else 'by hand', speed=speed,
               robot=goal.world_pose(node, frame), pin=pin)
    picture = ball_detector.upright_picture(node)
    if picture is not None:
        rec.image('before', picture)

    if not do_swing:
        log.warn('Tracking: roll the ball now')
        track = tracker.track_shot(node, start, frame, exclude, wait_for_motion=True)
        report(node, track, start, frame)
        log_track(rec, track)
        return track.status != 'timeout'

    yaw = goal.world_pose(node, frame)
    if yaw is None:
        return False
    direction = yaw[2]                            # the club sends the ball where the robot faces
    rec.update(stance=yaw)
    result = swing.swing(
        node, speed=speed, measure=True,
        before_downswing=lambda: tracker.aim_before_swing(node, start, direction, frame),
        after_downswing=lambda: tracker.track_shot(node, start, frame, exclude))
    rec.update(motion=result.motion)
    if result.after is not None:
        report(node, result.after, start, frame)
        log_track(rec, result.after)
    else:
        rec.finish(result='no swing')
    return result.swung


def log_track(rec, track):
    rec.track(track)
    rec.update(status=track.status, rest=track.predicted_rest)
    rec.finish(result=track.status)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Track the rolling ball.')
    p.add_argument('--frame', default='odom', help='frame for positions (default odom)')
    p.add_argument('--pin', nargs=2, type=float, metavar=('X', 'Y'),
                   help='ignore the white pin standing at (X, Y) in --frame')
    p.add_argument('--swing', action='store_true', help='hit the ball and track the shot')
    p.add_argument('--speed', type=float, default=None, help='downswing speed with --swing (rad/s)')
    a = p.parse_args()
    run_node('track_test', track_test, a.frame, a.pin, a.swing, a.speed)
