#!/usr/bin/env python3
"""Choose a shot offline (G3, game/shot_planner.py): no robot or ROS needed.

    python3 ~/mini_golf/scripts/plan_shot.py --ball 1.5 -0.7 --target 2.5 0.0
    python3 ~/mini_golf/scripts/plan_shot.py --ball 1.0 0.0 --target 3.0 0.0 --box 1.8 -0.5 2.2 0.5
    python3 ~/mini_golf/scripts/plan_shot.py --ball 1.5 -0.7 --target 2.5 0.0 \\
        --grid output/games/20261208_101500_approach          # the map a robot run saved

The map: --grid (a game folder with obstacles.npz, or the .npz itself), else an
empty floor with walls round --room X0 X1 Y0 Y1 (default -1 6 -3 3), plus any
--box X0 Y0 X1 Y1 rectangles. The swing is the calibration in
config/swing_calibration.yaml (bias, scatter, distance by speed); the pin's
size is course.yaml's. Prints the best candidates (direction, speed, chance of
a hit, where misses end) and where the robot would stand, and saves a picture
to output/plans/plan_<time>.png (--plot to choose): the simulated rest points
of each candidate (the best in green), its direction from the ball, the pin
(red star) and the best stance (blue).
"""
import argparse
import math
import os
import sys
import time

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf import paths
from mini_golf.game import record, shot_planner
from mini_golf.world import obstacles


def load_map(grid_arg, room, boxes):
    if grid_arg:
        g = paths.resolve(grid_arg)
        folder, name = (os.path.dirname(g), os.path.basename(g)[:-4]) if g.endswith('.npz') else (g, 'obstacles')
        data = record.load_grid(folder, name)
        if data is None:
            sys.exit(f'No obstacle map in {grid_arg}')
        static, seen, origin, res = data
        grid = obstacles.ObstacleGrid(origin, res, static.shape[1], static.shape[0], static=static | seen)
    else:
        x0, x1, y0, y1 = room
        grid = obstacles.ObstacleGrid.empty(((x0 + x1) / 2, (y0 + y1) / 2), size=max(x1 - x0, y1 - y0) + 0.6)
        for r in range(grid.height):
            for c in range(grid.width):
                x, y = grid.to_world(c, r)
                if not (x0 < x < x1 and y0 < y < y1):
                    grid.static[r, c] = True
    for bx0, by0, bx1, by1 in boxes:
        for r in range(grid.height):
            for c in range(grid.width):
                x, y = grid.to_world(c, r)
                if bx0 <= x <= bx1 and by0 <= y <= by1:
                    grid.static[r, c] = True
    grid._dist = None
    return grid


def main(argv=None):
    p = argparse.ArgumentParser(description='Choose a shot offline.')
    p.add_argument('--ball', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    p.add_argument('--target', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    p.add_argument('--grid', help='a game folder (or .npz) with the obstacle map a run saved')
    p.add_argument('--room', nargs=4, type=float, default=[-1, 6, -3, 3], metavar=('X0', 'X1', 'Y0', 'Y1'))
    p.add_argument('--box', nargs=4, type=float, action='append', default=[], metavar=('X0', 'Y0', 'X1', 'Y1'))
    p.add_argument('--plot', help='where to save the picture')
    p.add_argument('--seed', type=int, default=shot_planner.SEED)
    a = p.parse_args(argv)
    grid = load_map(a.grid, a.room, a.box)
    ball, target = tuple(a.ball), tuple(a.target)
    plan = shot_planner.plan_shot(grid, ball, target, seed=a.seed)
    print(f'Planned in {plan.seconds:.1f} s ({plan.evaluated} candidates)')
    if plan.best is None:
        print(f'No shot: {plan.reason}')
        return 1
    for i, c in enumerate(plan.top, 1):
        print(f'{i}. {shot_planner.describe(c, ball, target)}')
    x, y, yaw = plan.best.stance.pose
    print(f'The robot would stand at ({x:.2f}, {y:.2f}) facing {math.degrees(yaw):.1f} deg')
    out = paths.resolve(a.plot, output=True) if a.plot else os.path.join(
        paths.OUTPUT_DIR, 'plans', f'plan_{time.strftime("%Y%m%d_%H%M%S")}.png')
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    import cv2
    cv2.imwrite(out, shot_planner.draw(grid, ball, target, plan))
    print('Saved', out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
