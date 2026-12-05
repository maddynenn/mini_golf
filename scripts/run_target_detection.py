#!/usr/bin/env python3
"""Find the target (the white bowling pin) with the camera and the lidar.

Needs the navigation launch (driver, lidar, TF) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py):

    python3 ~/mini_golf/scripts/run_target_detection.py --at 2.0 0.0 [--frame base_link] [--n 10]
    python3 ~/mini_golf/scripts/run_target_detection.py            # real course: config/course.yaml
    python3 ~/mini_golf/scripts/run_target_detection.py --at 2.0 0.0 --move-test

--at X Y: where the pin should be (m) in --frame (default base_link: x forward,
y left, from the middle of the base). Without --at, the target from
config/course.yaml is used, in the map frame (real course only). Detections
more than 0.5 m from it are ignored.

The head looks at the pin, then each reading logs the camera's, the lidar's and
the combined position. A picture is saved to output/target/target.png (upright;
the pin's white pixels are what the camera uses).

--move-test: measures the pin, then asks you to push it a little (1, 2, 3 cm...)
and press Enter, and logs how far it was seen to move each time; type q to stop.
That tells hit detection how small a knock it can notice.
"""
import argparse
import math
import os

import _paths  # noqa: F401  (makes mini_golf importable)

import cv2

from mini_golf import paths
from mini_golf.game import course
from mini_golf.game.help import prompt
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, head, target_detector
from mini_golf.ros_utils import run_node

OUT_DIR = os.path.join(paths.OUTPUT_DIR, 'target')


def fmt(p):
    return '-' if p is None else f'({p[0]:.3f}, {p[1]:.3f})'


def save_picture(node):
    if node.latest_color is None:
        return
    bgr = ball_detector._bridge.imgmsg_to_cv2(node.latest_color, desired_encoding='bgr8')
    upright = cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)
    os.makedirs(OUT_DIR, exist_ok=True)
    cv2.imwrite(os.path.join(OUT_DIR, 'target.png'), upright)
    cv2.imwrite(os.path.join(OUT_DIR, 'target_mask.png'), ball_detector.white_mask(upright))
    node.get_logger().info(f'Saved target.png and target_mask.png to {OUT_DIR}')


def detect(node, expected, frame, n, move_test):
    log = node.get_logger()
    shape = course.TARGET_SHAPE
    ball_detector.setup(node)
    goal.setup(node)                                     # lidar subscription (node.nav_scan)
    head.look_at(node, (expected[0], expected[1], shape.height / 2), frame)
    ball_detector.wait_for_fresh_frames(node, 3.0)
    save_picture(node)
    seen = 0
    for i in range(n):
        ball_detector.wait_for_fresh_frames(node, 3.0)
        est = target_detector.locate_target(node, expected, shape, frame)
        seen += est.source != 'config'
        log.info(f'[{i}] camera {fmt(est.camera)}  lidar {fmt(est.lidar)}  -> '
                 f'{fmt((est.x, est.y))} from {est.source}')
    log.info(f'Seen on {seen} of {n} readings (expected at {fmt(expected)} in {frame})')
    if not move_test:
        return seen > 0

    base = target_detector.measure_target(node, expected, shape, frame, n=10)
    log.info(f'Pin at {fmt((base.x, base.y))} from {base.source}')
    while True:
        answer = prompt(node, 'Push the pin a little (1, 2, 3 cm...), then press Enter, '
                              'or type q to stop')
        if answer is None or answer == 'q':
            break
        now = target_detector.measure_target(node, expected, shape, frame, n=10)
        log.info(f'Pin now at {fmt((now.x, now.y))} from {now.source}: moved '
                 f'{math.hypot(now.x - base.x, now.y - base.y) * 100:.1f} cm '
                 f'(camera {fmt(now.camera)}, lidar {fmt(now.lidar)})')
        base = now
    return True


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Find the target pin.')
    p.add_argument('--at', nargs=2, type=float, metavar=('X', 'Y'),
                   help='where the pin should be, in --frame (default: course.yaml, map frame)')
    p.add_argument('--frame', default=None, help='frame of --at (default base_link)')
    p.add_argument('--n', type=int, default=10, help='number of readings (default 10)')
    p.add_argument('--move-test', action='store_true', help='measure how small a push is seen')
    a = p.parse_args()
    if a.at is not None:
        expected, frame = tuple(a.at), a.frame or 'base_link'
    elif course.USE_MAP:
        expected, frame = course.TARGET, 'map'
    else:
        p.error('test room (use_map: false): give --at X Y (e.g. in base_link)')
    run_node('target_test', detect, expected, frame, a.n, a.move_test)
