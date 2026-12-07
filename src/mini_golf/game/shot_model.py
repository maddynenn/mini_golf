"""How far and in which direction the ball goes for a given swing speed.

    MODEL                         the model from config/swing_calibration.yaml
                                  (written by scripts/calibrate_swing.py), or
                                  rough defaults if it doesn't exist
    MODEL.distance(speed)         expected roll distance (m) for a downswing speed (rad/s)
    MODEL.speed_for_distance(d)   the downswing speed that rolls the ball d metres
    MODEL.launch_speed(speed)     the ball's speed just after the hit (m/s)
    MODEL.sample(speed, rng)      a random (distance, direction) with the measured
                                  scatter; direction is relative to where the robot faces
    fit(shots)                    a ShotModel from measured shots (no ROS)

Model: distance = k * speed^power. With an ideal hit (launch speed proportional
to the wrist speed, constant rolling deceleration) power would be 2. On the
robot it isn't: R1's shots on carpet fit power ~1 (the club stays in contact
through an arc, and the carpet doesn't slow the ball at a constant rate), and
k * speed^2 left a 52 % distance scatter against 14 % for the fitted power. So
fit() fits both k and power (log-log least squares, power kept within
POWER_RANGE), when the shots cover at least two speeds; with one speed, power
stays 2. Files without a power (written before) read as power 2.
R2 (2026-12-05, the new stiffer club) showed the distance flattening above
~2 rad/s (2.0, 2.5 and 3.0 asked all rolled ~1.8 m; 3.0 reached only 2.5 at
impact), which no power law follows. So fit() also keeps a table: the median
distance at each calibrated speed, made non-decreasing (pooled where a faster
speed rolled less), interpolated in between. With a table (two speeds or more)
distance() and speed_for_distance() use it, and speed_for_distance() gives the
slowest speed that reaches the distance (no harder than needed on the flat
part); k and power are still fitted and saved, and used without a table (old
files). The distance scatter is then relative to the table.
The deceleration comes from fitting each tracked roll's distance over time.
Direction: the mean angle (bias, relative to the robot's heading) and its
standard deviation. Distance scatter: the standard deviation of
distance / (k speed^power) - 1.
"""
import math
import os
from collections import namedtuple

import numpy as np
import yaml

from mini_golf import paths

Shot = namedtuple('Shot', 'speed start heading rest track')
# speed: the downswing speed asked for (rad/s). start, rest: the ball's (x, y)
# before and after, in a world frame (odom). heading: the robot's yaw then
# (rad, same frame). track: [(t, x, y), ...] while it rolled (may be empty).

# Rough defaults, used until the swing is calibrated (calibrate_swing.py).
DEFAULTS = {'k': 0.5, 'decel': 0.4, 'direction_bias': 0.0, 'direction_sd': math.radians(3.0),
            'distance_sd': 0.15, 'min_speed': 0.5, 'max_speed': 3.0, 'shots': 0, 'power': 2.0}
POWER_RANGE = (0.5, 3.0)    # the fitted power is kept within this (few or odd shots)
MIN_SPEED_SPREAD = 0.1      # rad/s, shots must cover this range of speeds to fit the power
MIN_TRACK_POINTS = 6        # moving points needed to fit a roll's deceleration
STOP_MARGIN = 0.02          # m, the roll is over once the ball is this close to where it ended
REST_POINTS = 5             # the last points of a track, averaged for where it ended


class ShotModel:
    def __init__(self, k, decel, direction_bias, direction_sd, distance_sd, min_speed, max_speed,
                 shots=0, power=2.0, table=None):
        self.k, self.decel, self.power = float(k), float(decel), float(power)
        # [(speed, distance)], speeds increasing, distances non-decreasing; or None
        self.table = None if not table or len(table) < 2 else [(float(a), float(b)) for a, b in table]
        self.direction_bias, self.direction_sd = float(direction_bias), float(direction_sd)
        self.distance_sd = float(distance_sd)
        self.min_speed, self.max_speed = float(min_speed), float(max_speed)
        self.shots = int(shots)

    @property
    def calibrated(self):
        return self.shots > 0

    def distance(self, speed):
        if self.table is not None:
            sp, d = zip(*self.table)
            if speed <= sp[0]:          # below the table: scale the slowest down to zero
                return d[0] * max(speed, 0.0) / sp[0]
            return float(np.interp(speed, sp, d))     # flat beyond the fastest
        return self.k * max(speed, 0.0) ** self.power

    def speed_for_distance(self, distance):
        """Downswing speed (rad/s) for a roll of distance m, clamped to the
        calibrated range: with a table, the slowest speed that reaches it."""
        distance = max(distance, 0.0)
        if self.table is not None:
            sp, d = zip(*self.table)
            if distance <= d[0]:
                s = sp[0]
            elif distance >= d[-1]:
                s = sp[next(i for i, v in enumerate(d) if v >= d[-1])]
            else:
                i = next(i for i in range(1, len(d)) if d[i] >= distance)
                s = sp[i - 1] + (sp[i] - sp[i - 1]) * (distance - d[i - 1]) / max(d[i] - d[i - 1], 1e-9)
        else:
            s = (distance / self.k) ** (1.0 / self.power)
        return min(max(s, self.min_speed), self.max_speed)

    @property
    def max_distance(self):
        if self.table is not None:
            return self.table[-1][1]
        return self.distance(self.max_speed)

    def launch_speed(self, speed):
        return math.sqrt(2 * self.decel * self.distance(speed))

    def sample(self, speed, rng):
        """(distance, direction) with the measured scatter. rng: numpy Generator."""
        d = self.distance(speed) * max(0.0, 1 + rng.normal(0, self.distance_sd))
        return d, self.direction_bias + rng.normal(0, self.direction_sd)

    def as_dict(self):
        return {'k': self.k, 'power': self.power, 'decel': self.decel,
                'direction_bias': self.direction_bias,
                'direction_sd': self.direction_sd, 'distance_sd': self.distance_sd,
                'min_speed': self.min_speed, 'max_speed': self.max_speed, 'shots': self.shots,
                'table': self.table}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def roll_deceleration(track):
    """Deceleration (m/s^2) from a track [(t, x, y), ...]: a quadratic fit of
    distance from the first point against time, up to the first point within
    STOP_MARGIN of where the ball ended (so the noisy points at rest don't
    flatten the fit). None if there aren't enough points while it rolled."""
    if len(track) < MIN_TRACK_POINTS:
        return None
    t = np.array([p[0] for p in track])
    xy = np.array([(p[1], p[2]) for p in track])
    s_all = np.hypot(xy[:, 0] - xy[0, 0], xy[:, 1] - xy[0, 1])
    final = float(np.mean(s_all[-REST_POINTS:]))
    last = int(np.argmax(s_all >= final - STOP_MARGIN))  # first point near the end
    t = t[:last + 1]
    if len(t) < MIN_TRACK_POINTS:
        return None
    s = s_all[:last + 1]
    c2, _, _ = np.polyfit(t - t[0], s, 2)                # s = c0 + c1 t + c2 t^2, decel = -2 c2
    a = -2 * c2
    return float(a) if a > 0 else None


def fit(shots, min_speed=None, max_speed=None):
    """ShotModel from measured Shots. Shots whose ball didn't move are left out."""
    rows = []
    for s in shots:
        d = math.hypot(s.rest[0] - s.start[0], s.rest[1] - s.start[1])
        if d < 0.05 or s.speed is None or s.speed <= 0:
            continue
        angle = wrap(math.atan2(s.rest[1] - s.start[1], s.rest[0] - s.start[0]) - s.heading)
        rows.append((s.speed, d, angle, roll_deceleration(s.track) if s.track else None))
    if not rows:
        raise ValueError('no shots where the ball moved')
    sp = np.array([r[0] for r in rows])
    d = np.array([r[1] for r in rows])
    k, power = fit_distance(sp, d)
    table = distance_table(sp, d)
    pred = np.array([ShotModel(k, 0.4, 0, 0, 0, 0, 1e9, power=power, table=table).distance(v) for v in sp])
    rel = d / pred - 1
    angles = np.array([r[2] for r in rows])
    decels = [r[3] for r in rows if r[3] is not None]
    return ShotModel(
        k=k,
        decel=float(np.median(decels)) if decels else DEFAULTS['decel'],
        direction_bias=float(np.mean(angles)),
        direction_sd=float(np.std(angles, ddof=1)) if len(rows) > 1 else DEFAULTS['direction_sd'],
        distance_sd=float(np.std(rel, ddof=1)) if len(rows) > 1 else DEFAULTS['distance_sd'],
        min_speed=float(min_speed if min_speed is not None else sp.min()),
        max_speed=float(max_speed if max_speed is not None else sp.max()),
        shots=len(rows), power=power, table=table)


SPEED_GROUP = 0.05          # rad/s: shots asked within this of each other are one speed


def distance_table(speeds, distances):
    """[(speed, median distance)] per calibrated speed, made non-decreasing by
    pooling neighbours where a faster speed rolled less (pool adjacent
    violators, weighted by the number of shots); None with under two speeds."""
    order = np.argsort(speeds)
    groups = []                                   # [speed, [distances]]
    for i in order:
        if groups and abs(speeds[i] - groups[-1][0]) <= SPEED_GROUP:
            groups[-1][1].append(distances[i])
        else:
            groups.append([float(speeds[i]), [float(distances[i])]])
    if len(groups) < 2:
        return None
    blocks = [[float(np.median(g[1])), len(g[1]), [g[0]]] for g in groups]   # value, weight, speeds
    i = 0
    while i < len(blocks) - 1:
        if blocks[i][0] > blocks[i + 1][0]:
            a, b = blocks[i], blocks[i + 1]
            w = a[1] + b[1]
            blocks[i:i + 2] = [[(a[0] * a[1] + b[0] * b[1]) / w, w, a[2] + b[2]]]
            i = max(i - 1, 0)
        else:
            i += 1
    return [(sp, v) for v, _, sps in blocks for sp in sps]


def fit_distance(speeds, distances, power_range=POWER_RANGE):
    """(k, power) for distance = k * speed^power, by least squares on the logs.
    With speeds spread less than MIN_SPEED_SPREAD, power is 2 and k is fitted
    alone. A power outside power_range is clamped and k refitted for it."""
    sp, d = np.asarray(speeds, float), np.asarray(distances, float)
    if sp.max() - sp.min() < MIN_SPEED_SPREAD:
        power = 2.0
    else:
        power, _ = np.polyfit(np.log(sp), np.log(d), 1)
        power = float(min(max(power, power_range[0]), power_range[1]))
    k = float(np.exp(np.mean(np.log(d) - power * np.log(sp))))   # log fit with the power fixed
    return k, power


def load(path=paths.SWING_CALIBRATION_FILE):
    """The ShotModel in path, or the rough DEFAULTS if it doesn't exist."""
    data = dict(DEFAULTS)
    if os.path.exists(path):
        with open(path) as f:
            data.update(yaml.safe_load(f) or {})
    return ShotModel(**data)


def save(model, path=paths.SWING_CALIBRATION_FILE, note=''):
    m = model.as_dict()
    lines = ['# Swing calibration: roll distance = k * speed^power, or the table below if there is one (speed = downswing wrist speed, rad/s).',
             '# Written by scripts/calibrate_swing.py' + (f' ({note})' if note else '') + '.',
             f'k: {m["k"]:.5f}               # m per (rad/s)^power',
             f'power: {m["power"]:.4f}',
             f'decel: {m["decel"]:.5f}            # m/s^2, rolling deceleration on this floor',
             f'direction_bias: {m["direction_bias"]:.5f}  # rad, mean direction relative to the robot\'s heading',
             f'direction_sd: {m["direction_sd"]:.5f}    # rad, its standard deviation',
             f'distance_sd: {m["distance_sd"]:.5f}      # relative standard deviation of the distance',
             f'min_speed: {m["min_speed"]:.2f}          # rad/s, the calibrated range',
             f'max_speed: {m["max_speed"]:.2f}',
             f'shots: {m["shots"]}']
    if m['table']:
        lines.append('# speed (rad/s) -> median roll (m), non-decreasing; used instead of k and power')
        lines.append('table:')
        lines += [f'  - [{sp:.2f}, {d:.3f}]' for sp, d in m['table']]
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


# --- Recorded shots (CSV, written by calibrate_swing.py) ---

CSV_FIELDS = ['speed', 'impact_speed', 'start_x', 'start_y', 'heading', 'rest_x', 'rest_y',
              'status', 'track_file']


def append_shot(path, shot, status, impact_speed=None, track_file=''):
    """Add a Shot to the CSV at path (written with a header if new); its track is
    saved next to it as track_file (a CSV of t, x, y) if given."""
    new = not os.path.exists(path)
    if shot.track and track_file:
        with open(os.path.join(os.path.dirname(path), track_file), 'w') as f:
            f.write('t,x,y\n' + ''.join(f'{tt:.3f},{x:.4f},{y:.4f}\n' for tt, x, y in shot.track))
    with open(path, 'a') as f:
        if new:
            f.write(','.join(CSV_FIELDS) + '\n')
        vals = [shot.speed, impact_speed, shot.start[0], shot.start[1], shot.heading,
                shot.rest[0], shot.rest[1], status, track_file]
        f.write(','.join('' if v is None else (f'{v:.4f}' if isinstance(v, float) else str(v))
                         for v in vals) + '\n')


def read_shots(path, statuses=('stopped',), skip=()):
    """[(Shot, status, impact_speed)] from a CSV written by append_shot, keeping
    only rows whose status is in statuses, and leaving out the shots numbered in
    skip (1 = the first row, counting every row)."""
    out = []
    with open(path) as f:
        header = f.readline().strip().split(',')
        for number, line in enumerate(f, 1):
            row = dict(zip(header, line.rstrip('\n').split(',')))
            if row['status'] not in statuses or number in skip:
                continue
            track = []
            if row.get('track_file'):
                tf = os.path.join(os.path.dirname(path), row['track_file'])
                if os.path.exists(tf):
                    with open(tf) as g:
                        g.readline()
                        track = [tuple(float(v) for v in ln.split(',')) for ln in g if ln.strip()]
            num = lambda k: float(row[k]) if row.get(k) else None   # noqa: E731
            out.append((Shot(num('speed'), (num('start_x'), num('start_y')), num('heading'),
                             (num('rest_x'), num('rest_y')), track), row['status'], num('impact_speed')))
    return out


MODEL = load()
