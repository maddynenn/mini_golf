#!/usr/bin/env python3
"""Summarise and draw a game log (a folder in output/games/, from game/record.py).

    python3 ~/mini_golf/scripts/show_game.py              # the newest folder
    python3 ~/mini_golf/scripts/show_game.py output/games/20261203_141500_calibration

Prints each stroke (where the ball started and stopped, the shot, the result)
and saves game.png in the folder: the obstacle map if one was saved (black =
walls, red = lidar), the target (star), and per stroke the ball's start (circle),
its track (line), where it stopped (x) and where the robot stood (arrow).
No robot or ROS needed.
"""
import argparse
import math
import os
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf import paths
from mini_golf.game import record


def newest(base=paths.GAMES_DIR):
    if not os.path.isdir(base):
        return None
    folders = [os.path.join(base, d) for d in os.listdir(base)
               if os.path.exists(os.path.join(base, d, record.GAME_FILE))]
    return max(folders, key=os.path.getmtime) if folders else None


def xy(v):
    return None if v is None else (float(v[0]), float(v[1]))


def rest_of(stroke):
    if stroke.get('rest') is not None:
        return xy(stroke['rest'])
    t = stroke.get('track')
    return xy(t['predicted_rest']) if t else None


def summary_lines(game):
    lines = [f'{game["kind"]} started {game["started"]}, {len(game["strokes"])} stroke(s)'
             + (f', result: {game["result"]}' if game.get('result') else '')]
    for s in game['strokes']:
        start, rest = xy(s.get('ball')), rest_of(s)
        moved = (f', moved {math.hypot(rest[0] - start[0], rest[1] - start[1]):.2f} m'
                 if start and rest else '')
        status = s.get('status') or (s.get('track') or {}).get('status', '')
        speed = s.get('speed')
        lines.append(f'  {s["number"]:2d}: ball {fmt(start)} -> {fmt(rest)}{moved}'
                     + (f', speed {speed:.2f} rad/s' if speed is not None else '')
                     + (f', {status}' if status else '')
                     + (f', {s["result"]}' if s.get('result') else ''))
    for h in game.get('help', []):
        lines.append(f'  help (stroke {h["stroke"]}): {h["reason"]} -> {h["answer"]!r}')
    return lines


def fmt(p):
    return '?' if p is None else f'({p[0]:.2f}, {p[1]:.2f})'


def draw(folder, game, out):
    import warnings
    warnings.filterwarnings('ignore', message='Unable to import Axes3D')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    fig, ax = plt.subplots(figsize=(8, 8))
    grid = record.load_grid(folder)
    if grid is not None:
        static, seen, origin, res = grid
        img = np.ones(static.shape + (3,))
        img[seen] = (0.7, 0.15, 0.15)
        img[static] = (0, 0, 0)
        h, w = static.shape
        ax.imshow(img, origin='lower', extent=(origin[0], origin[0] + w * res,
                                               origin[1], origin[1] + h * res))
    pts = []
    target = game['settings'].get('target') if game['settings'].get('use_map') else None
    target = xy(game.get('target') or target)
    for s in game['strokes']:
        start, rest = xy(s.get('ball')), rest_of(s)
        t = s.get('track')
        if t and t.get('points'):
            ax.plot([p[1] for p in t['points']], [p[2] for p in t['points']], '-', lw=1)
        if start:
            ax.plot(*start, 'o', mfc='none', mec='tab:blue')
            ax.annotate(str(s['number']), start, textcoords='offset points', xytext=(4, 4))
            pts.append(start)
        if rest:
            ax.plot(*rest, 'x', color='tab:red')
            pts.append(rest)
        if s.get('stance'):
            x, y, a = s['stance'][:3]
            ax.arrow(x, y, 0.3 * math.cos(a), 0.3 * math.sin(a), width=0.02, color='tab:gray')
            pts.append((x, y))
        if s.get('target'):
            target = xy(s['target'])
    if target:
        ax.plot(*target, '*', ms=15, color='gold', mec='k')
        pts.append(target)
    if pts and grid is None:
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        pad = 0.5
        ax.set_xlim(min(xs) - pad, max(xs) + pad)
        ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.set_aspect('equal')
    ax.set_xlabel(f'x (m, {game["settings"].get("world_frame", "")})')
    ax.set_ylabel('y (m)')
    ax.set_title(f'{game["kind"]} {game["started"]}')
    ax.grid(alpha=0.3)
    fig.savefig(out, dpi=100, bbox_inches='tight')
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description='Summarise and draw a game log.')
    p.add_argument('folder', nargs='?', help='a folder in output/games/ (default: the newest)')
    a = p.parse_args()
    folder = paths.resolve(a.folder) if a.folder else newest()
    if folder is None or not os.path.exists(os.path.join(folder, record.GAME_FILE)):
        sys.exit(f'No game log found ({folder or paths.GAMES_DIR})')
    game = record.load(folder)
    print('\n'.join(summary_lines(game)))
    out = os.path.join(folder, 'game.png')
    draw(folder, game, out)
    print(f'Saved {out}')


if __name__ == '__main__':
    main()
