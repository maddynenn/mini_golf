#!/usr/bin/env python3
"""How jumpy are the ball tracks in the robot's logs, and does it follow the
head's motion? (P4 follow-up; devtools/track_analysis.py.) No robot or ROS needed.

    python3 ~/mini_golf/scripts/analyze_tracks.py                      # every log in output/games/
    python3 ~/mini_golf/scripts/analyze_tracks.py output/games/20261210_*_calibration
    python3 ~/mini_golf/scripts/analyze_tracks.py output/calibration/*_track.csv   # CSVs: no head data
    python3 ~/mini_golf/scripts/analyze_tracks.py --each --plot output/track_analysis.png

For each point it measures how far it is from a running median of its
neighbours, along and across the camera's line of sight, and splits moving
from still. With the head data P4 logs (Track.head, in game logs from after
2026-12-05), it also groups the jumps by head speed and fits the noise model
the tracker uses, then suggests tracker.HEAD_MOTION_SIGMA (or says the jumps
don't follow the head). --skip SOURCE leaves out tracks whose name contains it
(e.g. a stroke the tracker lost to something else).
"""
import argparse
import math
import os
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf import paths
from mini_golf.devtools import track_analysis as ta
from mini_golf.perception import tracker


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('paths', nargs='*', default=[paths.GAMES_DIR],
                   help='game folders, game.json files, track CSVs, or folders of them '
                        '(default output/games)')
    p.add_argument('--each', action='store_true', help='also a line per track')
    p.add_argument('--skip', nargs='+', default=[], metavar='SOURCE',
                   help='leave out tracks whose name contains this (e.g. "stroke 8")')
    p.add_argument('--plot', metavar='PNG', help='save a scatter of the jumps against head speed x range')
    a = p.parse_args(argv)
    a.paths = [paths.resolve(x) for x in a.paths]       # output/... works from any folder
    if a.plot:
        a.plot = paths.resolve(a.plot, output=True)
    tracks = [t for t in ta.load(a.paths) if not any(s in t.source for s in a.skip)]
    if not tracks:
        print('No tracks found in', ', '.join(a.paths))
        return 1
    rows = []
    for t in tracks:
        r = ta.residuals(t)
        rows += r
        if a.each:
            s = ta.summarise(r)
            print(f'{t.source}: {len(t.points)} points, {len(t.head)} with head data; rms '
                  f'{s["rms_along"] * 100:.1f} / {s["rms_across"] * 100:.1f} cm along / across')
    print(f'{len(tracks)} tracks')
    print('\n'.join(ta.report(ta.summarise(rows), tracker.HEAD_MOTION_SIGMA, tracker.POS_SIGMA)))
    if a.plot:
        h = [r for r in rows if math.isfinite(r.head_speed)]
        if not h:
            print('No head data to plot')
        else:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(6, 4))
            ax.scatter([r.head_speed * r.range for r in h], [abs(r.across) * 100 for r in h], s=6,
                       label='across the line of sight')
            ax.scatter([r.head_speed * r.range for r in h], [abs(r.along) * 100 for r in h], s=6,
                       label='along it')
            ax.set_xlabel('head speed x range (rad/s x m)')
            ax.set_ylabel('jump (cm)')
            ax.legend()
            fig.tight_layout()
            os.makedirs(os.path.dirname(os.path.abspath(a.plot)), exist_ok=True)
            fig.savefig(a.plot, dpi=120)
            print('Saved', a.plot)
    return 0


if __name__ == '__main__':
    sys.exit(main())
