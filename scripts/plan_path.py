#!/usr/bin/env python3
"""Ask Nav2's planner for a path from a start pose to a goal pose and save a picture.

Needs launch/plan_only.launch.py running (no robot or simulator).

    python3 ~/mini_golf/scripts/plan_path.py SX SY SYAW GX GY GYAW \
        [--obstacle X Y R]... [--png FILE]
    python3 ~/mini_golf/scripts/plan_path.py --interactive [--obstacle X Y R]...

--interactive (launch with use_rviz:=true): set the start with RViz's
"2D Pose Estimate", the goal with "2D Goal Pose", and add/remove fake obstacles
with "Publish Point" (click empty floor to add one, click an obstacle to remove
it). The path is re-planned and drawn after every change; Ctrl-C to stop.

Poses are in the map frame (m, m, rad). --obstacle adds a round obstacle that is
NOT on the map (centre X, Y, radius R in m); it is reported by a fake lidar scan
from the robot at the start pose, the way the real lidar would see it, so it
must be within 1.5 m of the start (the costmap's obstacle_max_range).

Prints whether a path was found, its length, how much longer it is than the
straight line, the planning time and the highest costmap cost along it, and
saves a picture (default output/planning/plan.png).
"""
import argparse
import os

import _paths  # noqa: F401  (makes mini_golf importable)
import rclpy

from mini_golf.devtools.planning import (RESULTS_DIR, interactive, plan, save_png,
                                         start_node, summary)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('pose', type=float, nargs='*', metavar='SX SY SYAW GX GY GYAW',
                        help='start and goal (map frame: m, m, rad)')
    parser.add_argument('--interactive', action='store_true',
                        help='set start/goal/obstacles from RViz (launch with use_rviz:=true)')
    parser.add_argument('--obstacle', nargs=3, type=float, action='append', default=[],
                        metavar=('X', 'Y', 'R'), help='extra round obstacle (repeatable)')
    parser.add_argument('--png', default=os.path.join(RESULTS_DIR, 'plan.png'))
    args = parser.parse_args()
    if not args.interactive and len(args.pose) != 6:
        parser.error('give SX SY SYAW GX GY GYAW, or --interactive')
    obstacles = [tuple(o) for o in args.obstacle]

    node = start_node()
    try:
        if args.interactive:
            interactive(node, obstacles)
            return
        result = plan(node, tuple(args.pose[:3]), tuple(args.pose[3:]), obstacles)
        print(summary(result))
        save_png(result, args.png)
        print(f'picture: {os.path.abspath(args.png)}')
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
