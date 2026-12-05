"""How jumpy are the ball tracks, and does it follow the head's motion? No ROS.
scripts/analyze_tracks.py runs it on robot logs.

    tracks = load(paths)            # TrackData from game folders, game.json files or track CSVs
    rows = residuals(track)         # per point: off a running median, along / across the line of sight
    s = summarise(rows_of_all)      # rms by direction, moving vs still, by head speed; the fit
    print('\\n'.join(report(s)))

R1 (2026-12-03) showed the tracker's points jumping 10-40 cm while the ball
rolled, mostly across the camera's line of sight. P4 then made each detection's
noise grow with the head's speed (tracker.detection_sigma: POS_SIGMA +
HEAD_MOTION_SIGMA x head speed x range) and logged the head with every point
(Track.head). This checks that on the robot's logs: are the jumps larger when
the head turns fast, and what HEAD_MOTION_SIGMA do they suggest?

Residual of a point: its distance from the running median of the WINDOW points
round it. The line of sight runs from the robot (the stroke's stance or robot
pose in the log, else the origin) to the median point. The fit: per point,
(along^2 + across^2) / 2 (the per-axis variance) = s0^2 + (k * head speed *
range)^2, by least squares over the points with head data; k is the suggested
HEAD_MOTION_SIGMA, s0 the noise with the head still.
"""
import csv
import json
import math
import os
from collections import namedtuple

import numpy as np

WINDOW = 7                  # points in the running median (3 either side)
MOVING_SPEED = 0.15         # m/s of the smoothed path: faster = the ball is moving
SPEED_BINS = (0.0, 0.1, 0.3, 0.6, 1.0, math.inf)    # rad/s, head speed bins for the table
MIN_FIT_POINTS = 20

TrackData = namedtuple('TrackData', 'source points head robot')
# points: [(t, x, y)]; head: [(t, pan, tilt, pan speed, tilt speed, sigma)] per point, or [];
# robot: (x, y) of the robot during the track.

Row = namedtuple('Row', 'along across moving ball_speed head_speed range')


# --- loading ---

def _robot_xy(stroke):
    for key in ('stance', 'robot', 'robot_after'):
        p = stroke.get(key)
        if isinstance(p, (list, tuple)) and len(p) >= 2 and p[0] is not None:
            return (float(p[0]), float(p[1]))
    return (0.0, 0.0)


def load_game(path):
    """TrackData for each stroke with a track in a game folder or game.json."""
    if os.path.isdir(path):
        path = os.path.join(path, 'game.json')
    with open(path) as f:
        g = json.load(f)
    out = []
    for s in g.get('strokes', []):
        t = s.get('track')
        if not t or not t.get('points'):
            continue
        head = t.get('head') or []
        out.append(TrackData(f'{os.path.basename(os.path.dirname(path))} stroke {s.get("number")}',
                             [tuple(p) for p in t['points']], [tuple(h) for h in head], _robot_xy(s)))
    return out


def load_csv(path):
    """TrackData from a track CSV (t, x, y; no head data; the robot at the origin)."""
    pts = []
    with open(path) as f:
        for row in csv.reader(f):
            try:
                pts.append(tuple(float(v) for v in row[:3]))
            except (ValueError, IndexError):
                continue                                  # header / comment lines
    return [TrackData(os.path.basename(path), pts, [], (0.0, 0.0))] if pts else []


def load(paths):
    """TrackData from game folders, game.json files, track CSVs, or folders of
    game folders (e.g. output/games)."""
    out = []
    for p in paths:
        if os.path.isdir(p) and not os.path.exists(os.path.join(p, 'game.json')):
            for d in sorted(os.listdir(p)):
                q = os.path.join(p, d)
                if os.path.exists(os.path.join(q, 'game.json')):
                    out += load_game(q)
                elif d.endswith('.csv') and 'track' in d:
                    out += load_csv(q)
        elif p.endswith('.csv'):
            out += load_csv(p)
        else:
            out += load_game(p)
    return out


# --- the numbers ---

def residuals(track, window=WINDOW):
    """[Row] for each point with a full window round it."""
    pts = track.points
    k = window // 2
    rows = []
    for i in range(k, len(pts) - k):
        win = pts[i - k:i + k + 1]
        mx = float(np.median([p[1] for p in win]))
        my = float(np.median([p[2] for p in win]))
        dx, dy = pts[i][1] - mx, pts[i][2] - my
        lx, ly = mx - track.robot[0], my - track.robot[1]
        rng = math.hypot(lx, ly)
        if rng < 1e-6:
            continue
        ux, uy = lx / rng, ly / rng
        b0 = np.median([p[1:] for p in pts[i - k:i]], axis=0)
        b1 = np.median([p[1:] for p in pts[i + 1:i + k + 1]], axis=0)
        dt = pts[i + k][0] - pts[i - k][0]
        ball_speed = float(np.hypot(*(b1 - b0))) / dt * 2 if dt > 0 else 0.0
        head_speed = math.nan
        if len(track.head) == len(pts):
            _, _, _, vp, vt = track.head[i][:5]
            if vp is not None and vt is not None and math.isfinite(vp) and math.isfinite(vt):
                head_speed = math.hypot(vp, vt)
        rows.append(Row(dx * ux + dy * uy, -dx * uy + dy * ux, ball_speed > MOVING_SPEED,
                        ball_speed, head_speed, rng))
    return rows


def _rms(v):
    v = np.asarray(v, float)
    return float(np.sqrt(np.mean(v ** 2))) if len(v) else math.nan


def fit_head_motion(rows):
    """(s0, k, n) from rows with head data: per-axis variance = s0^2 + (k x head
    speed x range)^2 (least squares); None if too few points or no spread."""
    h = [r for r in rows if math.isfinite(r.head_speed)]
    if len(h) < MIN_FIT_POINTS:
        return None
    x = np.array([(r.head_speed * r.range) ** 2 for r in h])
    y = np.array([(r.along ** 2 + r.across ** 2) / 2 for r in h])
    if np.ptp(x) < 1e-9:
        return None
    A = np.stack([np.ones_like(x), x], axis=1)
    (a, b), *_ = np.linalg.lstsq(A, y, rcond=None)
    return (math.sqrt(max(a, 0.0)), math.sqrt(max(b, 0.0)), len(h))


def summarise(rows):
    """A dict of the numbers report() prints."""
    s = {'n': len(rows),
         'rms_along': _rms([r.along for r in rows]), 'rms_across': _rms([r.across for r in rows]),
         'moving': (sum(r.moving for r in rows), _rms([math.hypot(r.along, r.across) for r in rows if r.moving])),
         'still': (sum(not r.moving for r in rows),
                   _rms([math.hypot(r.along, r.across) for r in rows if not r.moving])),
         'jumps_10cm': sum(math.hypot(r.along, r.across) > 0.10 for r in rows)}
    h = [r for r in rows if math.isfinite(r.head_speed)]
    s['with_head'] = len(h)
    bins = []
    for lo, hi in zip(SPEED_BINS, SPEED_BINS[1:]):
        b = [r for r in h if lo <= r.head_speed < hi]
        bins.append((lo, hi, len(b), _rms([r.along for r in b]), _rms([r.across for r in b])))
    s['bins'] = bins
    # Does the jump grow with the head's speed? Over moving points only (the head is
    # mostly still when the ball is, so all points would mix in the ball's motion),
    # and against head speed alone (range alone would correlate too).
    hm = [r for r in h if r.moving]
    if len(hm) >= 3:
        e = np.array([math.hypot(r.along, r.across) for r in hm])
        v = np.array([r.head_speed for r in hm])
        s['corr'] = float(np.corrcoef(v, e)[0, 1]) if np.ptp(v) > 0 and np.ptp(e) > 0 else math.nan
    else:
        s['corr'] = math.nan
    s['fit'] = fit_head_motion(rows)
    return s


def report(s, current_k=None, current_s0=None):
    """Lines of text for a summary."""
    cm = lambda v: 'n/a' if not math.isfinite(v) else f'{v * 100:.1f} cm'   # noqa: E731
    lines = [f'{s["n"]} points: rms {cm(s["rms_along"])} along the line of sight, '
             f'{cm(s["rms_across"])} across it; {s["jumps_10cm"]} jumps over 10 cm',
             f'  ball moving: {s["moving"][0]} points, rms {cm(s["moving"][1])}; '
             f'still: {s["still"][0]} points, rms {cm(s["still"][1])}']
    if not s['with_head']:
        lines.append('  no head data in these logs (before P4\'s head log): can\'t relate the jumps '
                     'to the head\'s motion')
        return lines
    lines.append(f'  {s["with_head"]} points with head data; by head speed (rad/s):')
    for lo, hi, n, a, c in s['bins']:
        if n:
            top = '+' if math.isinf(hi) else f'{hi:.1f}'
            lines.append(f'    {lo:.1f}-{top}: {n:4d} points, rms {cm(a)} along, {cm(c)} across')
    lines.append(f'  correlation of the jump with head speed (ball moving): {s["corr"]:+.2f}')
    fit = s['fit']
    if fit is None:
        lines.append('  too few points (or no spread of head speeds) to fit the noise model')
        return lines
    s0, k, n = fit
    now = '' if current_k is None else f' (now {current_k})'
    now0 = '' if current_s0 is None else f' (now {current_s0})'
    lines.append(f'  fit over {n} points: noise with the head still {cm(s0)}{now0}, '
                 f'{k:.3f} m per rad/s per m of range{now}')
    if k < 0.005 or not math.isfinite(s['corr']) or s['corr'] < 0.2:
        lines.append('  -> the jumps barely follow the head\'s motion: look elsewhere (detection '
                     'at the ball\'s edge, other white things, TF timing)')
    else:
        lines.append(f'  -> suggest tracker.HEAD_MOTION_SIGMA = {k:.3f}'
                     + ('' if current_s0 is None else f', POS_SIGMA = {max(s0, 0.005):.3f}'))
    return lines
