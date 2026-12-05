"""The game log: one folder per game (or test run) with everything that happened,
for looking back at robot runs and tuning the models from them.

    rec = GameRecord('game')            # output/games/<date>_<time>_game/
    rec.stroke(ball=(x, y), target=(x, y))   # start a stroke (any fields)
    rec.update(shot={...}, stance=(x, y, yaw))   # add fields to the current stroke
    rec.track(track)                    # a tracker.Track for the current stroke
    rec.image('before', bgr)            # a picture, saved next to game.json
    rec.grid(grid)                      # the obstacle map (world.obstacles.ObstacleGrid)
    rec.event('lost the ball', where=(x, y))
    rec.help('ball stuck', answer='')
    rec.finish(result='hit', strokes=3)

game.json is rewritten after every change (atomically), so a crash keeps
everything up to then. It holds: kind, start time, the settings in use
(course, target shape, club and swing calibration), the strokes, events, help
requests and the result. Named tuples, numpy values and tuples are stored as
plain JSON. scripts/show_game.py draws and summarises a folder.
"""
import json
import math
import os
import time

import numpy as np

from mini_golf import paths

GAME_FILE = 'game.json'


def jsonable(v):
    """v as plain JSON data (named tuples -> dicts, numpy -> numbers/lists, nan -> None)."""
    if hasattr(v, '_asdict'):
        return {k: jsonable(x) for k, x in v._asdict().items()}
    if isinstance(v, dict):
        return {str(k): jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [jsonable(x) for x in v]
    if isinstance(v, np.ndarray):
        return jsonable(v.tolist())
    if isinstance(v, np.generic):
        return jsonable(v.item())
    if isinstance(v, float) and not math.isfinite(v):
        return None
    if isinstance(v, (str, int, float, bool)) or v is None:
        return v
    return str(v)


def current_settings():
    """The settings a game runs with, for the log."""
    from mini_golf.game import course, shot_model
    from mini_golf.manipulation import club
    return {'use_map': course.USE_MAP, 'test_room_driver': course.TEST_ROOM_DRIVER,
            'world_frame': course.world_frame(),
            'target': course.TARGET, 'target_from_start': course.TARGET_FROM_START,
            'target_shape': course.TARGET_SHAPE, 'club_points': club.CLUB.points,
            'club_face_angle': club.FACE_ANGLE, 'swing_model': shot_model.MODEL.as_dict(),
            'swing_calibrated': shot_model.MODEL.calibrated}


class GameRecord:
    def __init__(self, kind='game', base_dir=None, note='', settings=None):
        base_dir = paths.GAMES_DIR if base_dir is None else base_dir
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.dir = os.path.join(base_dir, f'{stamp}_{kind}')
        n = 1
        while os.path.exists(self.dir):
            n += 1
            self.dir = os.path.join(base_dir, f'{stamp}_{kind}_{n}')
        os.makedirs(self.dir)
        self.t0 = time.time()
        self.data = {'kind': kind, 'started': time.strftime('%Y-%m-%d %H:%M:%S'), 'note': note,
                     'settings': current_settings() if settings is None else settings,
                     'strokes': [], 'events': [], 'help': [], 'result': None}
        self._save()

    @property
    def path(self):
        return os.path.join(self.dir, GAME_FILE)

    def _now(self):
        return round(time.time() - self.t0, 3)

    def _save(self):
        tmp = self.path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(jsonable(self.data), f, indent=1)
        os.replace(tmp, self.path)

    def _current(self):
        if not self.data['strokes']:
            self.stroke()
        return self.data['strokes'][-1]

    def stroke(self, **fields):
        """Start a new stroke with these fields. Returns its number (1, 2, ...)."""
        s = {'number': len(self.data['strokes']) + 1, 'started': self._now()}
        s.update(fields)
        self.data['strokes'].append(s)
        self._save()
        return s['number']

    def update(self, **fields):
        self._current().update(fields)
        self._save()

    def track(self, track):
        """Store a tracker.Track (its points as [t, x, y] lists) in the current stroke."""
        self._current()['track'] = jsonable(track)
        self._save()

    def image(self, name, bgr):
        """Save a picture (BGR array) as <stroke>_<name>.png and note it in the stroke."""
        import cv2
        s = self._current()
        filename = f'{s["number"]:02d}_{name}.png'
        cv2.imwrite(os.path.join(self.dir, filename), bgr)
        s.setdefault('images', []).append(filename)
        self._save()
        return filename

    def grid(self, grid, name='obstacles'):
        """Save an obstacle grid (static walls and lidar marks) as <name>.npz."""
        np.savez_compressed(os.path.join(self.dir, f'{name}.npz'), static=grid.static,
                            seen=np.isfinite(grid.seen_time), origin=np.array(grid.origin),
                            resolution=grid.resolution)
        self.data.setdefault('grids', []).append(f'{name}.npz')
        self._save()

    def event(self, what, **fields):
        e = {'t': self._now(), 'what': what}
        e.update(fields)
        if self.data['strokes']:
            e['stroke'] = self.data['strokes'][-1]['number']
        self.data['events'].append(e)
        self._save()

    def help(self, reason, answer=None):
        self.data['help'].append({'t': self._now(), 'reason': reason, 'answer': answer,
                                  'stroke': self.data['strokes'][-1]['number'] if self.data['strokes'] else None})
        self._save()

    def finish(self, **result):
        result.setdefault('duration', self._now())
        self.data['result'] = result
        self._save()


def load(folder):
    """The game.json data of a game folder (as dicts and lists)."""
    with open(os.path.join(folder, GAME_FILE)) as f:
        return json.load(f)


def load_grid(folder, name='obstacles'):
    """(static, seen, origin, resolution) from a saved grid, or None."""
    path = os.path.join(folder, f'{name}.npz')
    if not os.path.exists(path):
        return None
    d = np.load(path)
    return d['static'], d['seen'], tuple(d['origin']), float(d['resolution'])
