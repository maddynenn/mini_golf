#!/usr/bin/env python3
"""Point the head camera at a point, or keep it on the ball (head control test).

Needs the navigation launch (driver, TF) and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py):

    python3 ~/mini_golf/scripts/run_look_at.py X Y [Z] [--frame base_link]
    python3 ~/mini_golf/scripts/run_look_at.py --follow [--seconds 30]

X Y [Z]: the point (m) in --frame (default base_link: x forward, y left,
z = 0 on the floor). The head turns to it, then a picture with a cross at the
image centre is saved to output/look_at/look_at.png (turned upright). If the
ball is seen, it logs how far it is from the centre line (put the ball at the
point to check look_at: under ~3 deg is good).

--follow: find the ball, then keep the head on it for --seconds while someone
rolls it slowly by hand. Logs each position.
"""
import argparse
import math
import os
import time

import _paths  # noqa: F401  (makes mini_golf importable)

import cv2
from cv_bridge import CvBridge

from mini_golf import paths
from mini_golf.perception import ball_detector, head
from mini_golf.ros_utils import run_node

OUT_DIR = os.path.join(paths.OUTPUT_DIR, 'look_at')


def save_picture(node):
    if node.latest_color is None:
        node.get_logger().error('No camera picture to save: is the camera running?')
        return
    bgr = CvBridge().imgmsg_to_cv2(node.latest_color, desired_encoding='bgr8')
    upright = cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)     # the camera is mounted sideways
    h, w = upright.shape[:2]
    cv2.drawMarker(upright, (w // 2, h // 2), (0, 0, 255), cv2.MARKER_CROSS, 30, 2)
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, 'look_at.png')
    cv2.imwrite(path, upright)
    node.get_logger().info(f'Saved {path}')


def report_ball(node):
    ball_detector.FLOOR_FRAME = 'base_link'
    ball = ball_detector.find_ball(node)
    if ball is None:
        node.get_logger().info('Ball not seen in this view')
        return
    off = head.angle_off_axis(node, (ball[0], ball[1], ball_detector.BALL_RADIUS), 'base_link')
    node.get_logger().info(f'Ball at ({ball[0]:.2f}, {ball[1]:.2f}) in base_link, '
                           f'{"?" if off is None else f"{math.degrees(off):.1f}"} deg from the '
                           'image centre')


def look(node, point, frame):
    ball_detector.setup(node)          # camera subscriptions; also tilts the head down first
    goal = head.look_at(node, point, frame)
    if goal is None:
        return False
    node.get_logger().info(f'Head: pan {goal["joint_head_pan"]:+.2f}, '
                           f'tilt {goal["joint_head_tilt"]:+.2f} rad')
    time.sleep(1.0)
    save_picture(node)
    report_ball(node)
    return True


def follow(node, seconds):
    ball_detector.setup(node)
    ball_detector.FLOOR_FRAME = 'odom'           # doesn't move with the robot or the head
    log = node.get_logger()
    end = time.time() + seconds
    seen = 0
    while time.time() < end:
        ball = ball_detector.find_ball(node, quiet=True)
        if ball is not None:
            seen += 1
            head.follow(node, (ball[0], ball[1], ball_detector.BALL_RADIUS), 'odom')
            log.info(f'ball at ({ball[0]:.2f}, {ball[1]:.2f}) in odom')
        time.sleep(0.05)
    log.info(f'Follow done: ball seen {seen} times in {seconds:.0f} s')
    return seen > 0


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Point the head at a point, or follow the ball.')
    p.add_argument('point', nargs='*', type=float, metavar='X Y [Z]')
    p.add_argument('--frame', default='base_link', help='frame of the point (default base_link)')
    p.add_argument('--follow', action='store_true', help='keep the head on the ball')
    p.add_argument('--seconds', type=float, default=30.0, help='how long to follow (s)')
    a = p.parse_args()
    if a.follow:
        run_node('look_at_test', follow, a.seconds)
    else:
        if len(a.point) not in (2, 3):
            p.error('give X Y [Z], or --follow')
        pt = tuple(a.point) + ((0.0,) if len(a.point) == 2 else ())
        run_node('look_at_test', look, pt, a.frame)
