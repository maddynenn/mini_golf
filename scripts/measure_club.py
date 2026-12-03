#!/usr/bin/env python3
"""Measure where the club head is at impact, for several arm extensions, and
save it to config/club.yaml (manipulation/club.py reads it).

Needs the navigation launch (driver, TF) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py), the club in the
gripper, a ball, and room on the robot's right side:

    python3 ~/mini_golf/scripts/measure_club.py
    python3 ~/mini_golf/scripts/measure_club.py --extensions 0.1 0.2 0.3 --no-save

What happens:
1. The club is lowered to swing height turned to the backswing side, then
   turned slowly to the impact angle (wrist yaw 0, straight out). Keep the ball
   away until asked.
2. For each extension: the arm moves there, the head looks at the spot, and you
   are asked to place the ball in line with the middle of the club face, BALL_AHEAD
   (20 cm) in front of it (+x, towards the robot's front), and press Enter. Measure
   the 20 cm from the club face to the near side of the ball, straight forward. (A
   ball touching the club is hidden from the camera by the robot.) The camera
   measures the ball in base_link (median of 10 frames) and BALL_AHEAD is taken
   off x to get where the ball would touch the face. --ahead 0 = the ball touches
   the face.
3. At the swing's extension (swing.ARM_EXTENSION) you are also asked to slide
   the ball ~10 cm along the face, still the same distance in front of it: that
   gives the direction the face pushes the ball (the 20 cm doesn't change it).
4. The club is raised and tucked, and the points are written to
   config/club.yaml (unless --no-save), with how far they are from the hand
   measurements.
"""
import argparse
import math

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf import paths
from mini_golf.game.help import prompt
from mini_golf.manipulation import arm, club, swing
from mini_golf.perception import ball_detector, head
from mini_golf.ros_utils import run_node

EXTENSIONS = [0.05, 0.15, swing.ARM_EXTENSION, 0.3, 0.45]   # m
TURN_SPEED = 0.5            # rad/s, turning the lowered club to the impact angle
BALL_AHEAD = 0.20           # m, ball placed this far in front (+x) of touching the club face
MEASURE_FRAMES = 10
MAX_SPREAD = 0.02           # m, warn if the readings spread more than this


def measure(node, label):
    m = ball_detector.measure_ball(node, frame='base_link', n=MEASURE_FRAMES)
    log = node.get_logger()
    if m is None:
        log.error(f'{label}: ball not seen. Check output/debug/debug_color.png')
        ball_detector.save_debug_images(node)
        return None
    if m.spread > MAX_SPREAD:
        log.warn(f'{label}: readings spread {m.spread * 100:.1f} cm (ball moving?)')
    return m


def measure_club(node, extensions, save, ahead=BALL_AHEAD):
    log = node.get_logger()
    ball_detector.setup(node)
    if prompt(node, 'Keep the ball away from the club: it is about to be lowered') is None:
        return False

    swing.get_ready(node)                                 # lowered at the backswing side
    arm.move(node, {'joint_wrist_yaw': arm.WRIST_YAW_OUT}, velocity=TURN_SPEED,
             min_lift=swing.SWING_MIN_LIFT)               # to the impact angle, slowly

    if ahead > 0:
        where = (f'place the ball in line with the middle of the club face, {ahead * 100:.0f} cm in '
                 'front of it (towards the robot\'s front; club face to the near side of the ball)')
    else:
        where = 'place the ball touching the middle of the club face, on its front side'
    points, face_angle = [], None
    for i, e in enumerate(extensions):
        if i > 0 and prompt(node, 'Take the ball away from the club') is None:
            break
        arm.move(node, {'wrist_extension': e}, min_lift=swing.SWING_MIN_LIFT)
        fx, fy = club.formula_point(e)
        head.look_at(node, (fx + ahead, fy, 0.0), 'base_link')       # where the ball goes
        if prompt(node, f'Extension {e:.2f} m: {where}') is None:
            break
        m = measure(node, f'extension {e:.2f}')
        if m is None:
            continue
        hx, hy = club.head_from_ball((m.x, m.y), ahead)
        points.append((e, hx, hy))
        log.info(f'Extension {e:.2f} m: ball at ({m.x:.3f}, {m.y:.3f}) -> club head at '
                 f'({hx:.3f}, {hy:.3f}) in base_link; hand measurements say ({fx:.3f}, {fy:.3f}), '
                 f'{math.hypot(hx - fx, hy - fy) * 100:.1f} cm off')
        if abs(e - swing.ARM_EXTENSION) < 1e-6:
            keep = (f'keeping it {ahead * 100:.0f} cm in front of the face' if ahead > 0
                    else 'keeping it touching the face')
            if prompt(node, 'Slide the ball ~10 cm along the club face, towards the club\'s '
                            f'end, {keep}') is None:
                break
            m2 = measure(node, 'along the face')
            if m2 is not None and math.hypot(m2.x - m.x, m2.y - m.y) > 0.03:
                face_angle = club.face_angle_from((m.x, m.y), (m2.x, m2.y))
                log.info(f'Club face pushes the ball at {math.degrees(face_angle):+.1f} deg '
                         '(0 = straight ahead)')
            else:
                log.warn('Ball didn\'t move far enough along the face: no face angle')

    prompt(node, 'Take the ball away: the club is about to be raised and tucked')
    swing.follow_through(node)

    if len(points) < 2:
        log.error(f'Only {len(points)} point(s) measured: not saving')
        return False
    model = club.ClubModel(points, face_angle)
    for e in (0.1, swing.ARM_EXTENSION, 0.4):
        x, y = model.head(e)
        log.info(f'Fit: extension {e:.2f} m -> club head ({x:.3f}, {y:.3f})')
    log.info(f'Fit slope: y changes {model.by:+.3f} m per m of extension (expected about -1)')
    if save:
        club.save(model, note=f'{len(points)} points')
        log.info(f'Saved {paths.CLUB_FILE}')
    return True


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Measure the club head position at impact.')
    p.add_argument('--extensions', nargs='+', type=float, default=EXTENSIONS,
                   help=f'arm extensions to measure at (m), default {EXTENSIONS}')
    p.add_argument('--ahead', type=float, default=BALL_AHEAD,
                   help=f'm the ball is placed in front (+x) of the club face, default {BALL_AHEAD}; '
                        '0 = touching it')
    p.add_argument('--no-save', action='store_true', help="don't write config/club.yaml")
    a = p.parse_args()
    run_node('measure_club', measure_club, a.extensions, not a.no_save, a.ahead)
