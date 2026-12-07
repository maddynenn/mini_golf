#!/usr/bin/env python3
"""Detection-only test. No driving, no swinging.

Tilts the head down, saves what the camera sees (and the white-threshold mask)
to output/debug/, then runs find_ball() a few times and prints the (x, y) it
reports, and the median and spread of the readings.

Needs the head camera (ros2 launch stretch_core d435i_low_resolution.launch.py)
and the navigation launch (for TF; the map frame also needs localization):

    python3 ~/mini_golf/scripts/run_detection.py                       # 5 readings, map frame
    python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20
    python3 ~/mini_golf/scripts/run_detection.py --frame base_link --pin 1.5 0.0
    python3 ~/mini_golf/scripts/run_detection.py --frame base_link --keep-head   # after run_look_at.py

--frame: map (default), odom, or base_link (relative to the robot: x forward,
y left, from the middle of the base; easy to check with a tape measure).
--n: how many readings (each on a fresh camera frame).
--pin X Y: the target (bowling pin) stands at (X, Y) in --frame: its white
pixels are ignored, so a ball touching it can still be found (the pin's size
comes from target_shape in config/course.yaml).
--keep-head: don't tilt the head to its usual pose; look wherever it points
now (e.g. after run_look_at.py X Y).

What good output looks like:
    - output/debug/debug_color.png shows the white golf ball somewhere in the frame.
    - output/debug/debug_mask.png shows the ball as a white blob on a black
      background (the mask is the white threshold; if the ball is missing/partial,
      lower WHITE_LOWER's V or raise WHITE_UPPER's S in perception/ball_detector.py;
      other white things showing up is OK -- the size and floor-height checks
      reject them).
    - find_ball -> the ball's position, steady across the readings: a spread of
      ~1 cm at 1 m, ~3 cm at 3 m.
"""
import argparse

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import course
from mini_golf.perception import ball_detector
from mini_golf.ros_utils import run_node


def detect(node, frame='map', n=5, pin=None, keep_head=False):
    ball_detector.setup(node, tilt_head=not keep_head)
    # Save the current frame + white mask so we can eyeball them.
    ball_detector.save_debug_images(node)
    # Run detection a few times (the ball/robot are still, so it should be steady).
    log = node.get_logger()
    exclude = [] if pin is None else [ball_detector.pin_exclusion(pin[0], pin[1], course.TARGET_SHAPE)]
    points = []
    for i in range(n):
        if not ball_detector.wait_for_fresh_frames(node, 3.0):
            log.warn(f'[{i}] no fresh camera frame')
            continue
        d = ball_detector.detect_ball(node, frame=frame, exclude=exclude)
        log.info(f'[{i}] find_ball -> {None if d is None else (round(d.x, 3), round(d.y, 3))}'
                 + ('' if d is None else f'  ({d.depth:.2f} m from the camera)'))
        if d is not None:
            points.append((d.x, d.y))
    if points:
        m = ball_detector.summarise(points)
        log.info(f'Median ({m.x:.3f}, {m.y:.3f}) in {frame}, spread {m.spread * 100:.1f} cm, '
                 f'seen on {m.count} of {n} frames')
    else:
        log.info(f'Ball not seen on any of {n} frames')
    log.info(f'Done. The readings should match where the ball really is ({frame} frame).')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Detection-only test.')
    p.add_argument('--frame', default='map', help='map (default), odom or base_link')
    p.add_argument('--n', type=int, default=5, help='number of readings (default 5)')
    p.add_argument('--pin', nargs=2, type=float, metavar=('X', 'Y'),
                   help='ignore the white pin standing at (X, Y) in --frame')
    p.add_argument('--keep-head', action='store_true',
                   help="leave the head where it is (e.g. after run_look_at.py)")
    a = p.parse_args()
    run_node('detection_test', detect, a.frame, a.n, a.pin, a.keep_head)
