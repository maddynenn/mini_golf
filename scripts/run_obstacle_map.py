#!/usr/bin/env python3
"""Build the obstacle map from the lidar (and the map on the real course), and
save a picture of it.

Needs the navigation launch (driver, lidar, TF; on the real course also the map
and localization):

    python3 ~/mini_golf/scripts/run_obstacle_map.py [--seconds 10] [--no-turn]

For --seconds the lidar returns are folded into the grid. Unless --no-turn, the
base also turns once on the spot (the club is tucked first if it is out), which
doesn't matter for the lidar (it sees all round) but checks that marks stay put
while the robot turns. Then output/obstacles/grid.png is saved: black = map
walls, dark red = seen by the lidar, blue circle = the robot. Boxes put around
the robot should appear where they really are.
"""
import argparse
import math
import os
import time

import _paths  # noqa: F401  (makes mini_golf importable)

import cv2

from mini_golf import paths
from mini_golf.game import course
from mini_golf.navigation import base, goal
from mini_golf.ros_utils import run_node
from mini_golf.world import obstacles

OUT_DIR = os.path.join(paths.OUTPUT_DIR, 'obstacles')
PICTURE_SIZE = 10.0         # m, the square around the robot shown in the picture


def build(node, seconds, turn):
    log = node.get_logger()
    goal.setup(node)                                     # lidar subscription (node.nav_scan)
    frame = course.world_frame()
    pose = goal.world_pose(node, frame)
    if pose is None:
        return False
    om = obstacles.ObstacleMap(node, frame, use_map=course.USE_MAP, center=pose[:2])
    om.start()
    end = time.time() + seconds
    if turn:
        base.turn_in_place(node, 2 * math.pi)
    while time.time() < end:
        time.sleep(0.2)
    grid = om.snapshot()
    pose = goal.world_pose(node, frame) or pose
    counts = grid.counts()
    log.info(f'Obstacle map ({frame}): {counts["static"]} map wall cells, {counts["seen"]} cells '
             f'marked by the lidar ({grid.resolution * 100:.0f} cm cells)')
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, 'grid.png')
    cv2.imwrite(path, obstacles.draw(grid.crop(pose[:2], PICTURE_SIZE), robot=pose))
    log.info(f'Saved {path} ({PICTURE_SIZE:.0f} m square around the robot, x right, y up)')
    return counts['seen'] > 0


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Build and save the obstacle map.')
    p.add_argument('--seconds', type=float, default=10.0, help='how long to collect lidar scans')
    p.add_argument('--no-turn', action='store_true', help="don't turn the base")
    a = p.parse_args()
    run_node('obstacle_map_test', build, a.seconds, not a.no_turn)
