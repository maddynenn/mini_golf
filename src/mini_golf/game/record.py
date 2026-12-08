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

For debugging a run afterwards from its folder alone (no terminal needed):

    rec.capture_logs(node)              # every log line also goes to log.txt
    rec.start_trace(node, frame)        # robot pose, odometry and joints -> trace.csv, 5 Hz
    with rec.guard():                   # an error or Ctrl-C is logged (with the traceback)
        ...                             # and the result set to 'error' / 'interrupted'
    rec.save_json('lidar', data)        # any extra data, as <stroke>_<name>.json

log.txt and trace.csv are written line by line and flushed, and game.json is
rewritten after every change (atomically), so a crash or Ctrl-C keeps
everything up to then. It holds: kind, start time, the settings in use
(course, target shape, club and swing calibration), the strokes, events, help
requests and the result. Named tuples, numpy values and tuples are stored as
plain JSON. scripts/show_game.py draws and summarises a folder.
"""
import contextlib
import json
import math
import os
import threading
import time
import traceback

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
            'swing_calibrated': shot_model.MODEL.calibrated,
            'git': git_version(), 'config_files': config_files()}


def git_version():
    """The code the run used: commit, branch, and whether files were changed."""
    import subprocess

    def git(*args):
        try:
            return subprocess.run(['git', '-C', paths.REPO_ROOT, *args], capture_output=True,
                                  text=True, timeout=5).stdout.strip()
        except Exception:
            return ''
    return {'commit': git('rev-parse', '--short', 'HEAD'), 'branch': git('rev-parse', '--abbrev-ref', 'HEAD'),
            'changed': git('status', '--porcelain', '--untracked-files=no').splitlines()}


def config_files():
    """The text of the config files the run read (course, club, swing calibration)."""
    out = {}
    for f in (paths.COURSE_FILE, paths.CLUB_FILE, paths.SWING_CALIBRATION_FILE):
        try:
            with open(f) as fh:
                out[os.path.basename(f)] = fh.read()
        except OSError:
            out[os.path.basename(f)] = None
    return out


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
        global LAST
        LAST = self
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

    # --- for debugging a run from its folder ---

    def capture_logs(self, node):
        """From now on every node.get_logger() line also goes to log.txt (time
        since the start, level, message). Works for all the code the node runs."""
        real = node.get_logger()
        path = os.path.join(self.dir, 'log.txt')
        f = open(path, 'a', buffering=1)
        t0 = self.t0

        def write(level, msg):
            try:
                f.write(f'{time.time() - t0:9.3f} {level:5s} {msg}\n')
            except Exception:
                pass

        class Tee:
            # Each level calls the real logger from its own line: rclpy remembers
            # every line that logs and refuses a different severity from it
            # ("Logger severity cannot be changed between calls"), which crashed
            # every R3 approach run when all levels shared one line.
            def info(self, msg, *a, **k):
                write('INFO', msg)
                return real.info(msg, *a, **k)

            def warn(self, msg, *a, **k):
                write('WARN', msg)
                return real.warn(msg, *a, **k)

            def warning(self, msg, *a, **k):
                write('WARN', msg)
                return real.warning(msg, *a, **k)

            def error(self, msg, *a, **k):
                write('ERROR', msg)
                return real.error(msg, *a, **k)

            def fatal(self, msg, *a, **k):
                write('FATAL', msg)
                return real.fatal(msg, *a, **k)

            def debug(self, msg, *a, **k):
                write('DEBUG', msg)
                return real.debug(msg, *a, **k)

            def __getattr__(self, name):
                return getattr(real, name)
        tee = Tee()
        node.get_logger = lambda: tee
        self.data.setdefault('files', []).append('log.txt')
        self._save()
        return tee

    TRACE_JOINTS = ('joint_lift', 'wrist_extension', 'joint_wrist_yaw', 'joint_head_pan', 'joint_head_tilt')

    def start_trace(self, node, frame, period=0.2):
        """Sample the robot every period s in a background thread into trace.csv:
        time, the pose in frame (x, y, yaw), the odometry pose, the driver mode,
        and the joints in TRACE_JOINTS. stop_trace() (or the guard) ends it."""
        path = os.path.join(self.dir, 'trace.csv')
        f = open(path, 'a', buffering=1)
        f.write('t,x,y,yaw,odom_x,odom_y,odom_yaw,mode,' + ','.join(self.TRACE_JOINTS) + '\n')
        stop = threading.Event()
        self._trace_stop = stop

        def pose_in(target):
            """(x, y, yaw) of base_link in target from TF, quietly (no log lines)."""
            from rclpy.time import Time
            from mini_golf.ros_utils import yaw_from_quaternion
            t = node.tf2_buffer.lookup_transform(target, 'base_link', Time())
            return (t.transform.translation.x, t.transform.translation.y,
                    yaw_from_quaternion(t.transform.rotation))

        def fmt(p):
            return [f'{v:.4f}' for v in p] if p is not None else ['', '', '']

        from mini_golf.ros_utils import floor_pose

        def loop():
            while not stop.is_set():
                row = [f'{time.time() - self.t0:.2f}']
                try:
                    odom = tuple(float(v) for v in floor_pose(node)[0])
                except Exception:
                    odom = None
                try:
                    world = odom if frame == 'odom' else pose_in(frame)
                except Exception:
                    world = None
                row += fmt(world) + fmt(odom)
                row.append(str(getattr(getattr(node, 'mode', None), 'data', '')))
                js = getattr(node, 'joint_state', None)
                names = list(getattr(js, 'name', []) or [])
                pos = list(getattr(js, 'position', []) or [])
                for j in self.TRACE_JOINTS:
                    i = names.index(j) if j in names else -1
                    row.append(f'{pos[i]:.4f}' if 0 <= i < len(pos) else '')
                try:
                    f.write(','.join(row) + '\n')
                except Exception:
                    return
                stop.wait(period)
        threading.Thread(target=loop, daemon=True).start()
        self.data.setdefault('files', []).append('trace.csv')
        self._save()

    def stop_trace(self):
        stop = getattr(self, '_trace_stop', None)
        if stop is not None:
            stop.set()

    @contextlib.contextmanager
    def guard(self):
        """Run a block; an exception or Ctrl-C is recorded (event 'exception' with
        the traceback; the result 'error' or 'interrupted' if none was set yet),
        then raised again. The trace is stopped at the end either way."""
        try:
            yield self
        except BaseException as e:
            kind = 'interrupted' if isinstance(e, KeyboardInterrupt) else 'error'
            self.event('exception', kind=kind, error=repr(e), traceback=traceback.format_exc())
            if self.data.get('result') is None:
                self.finish(result=kind, error=repr(e))
            raise
        finally:
            self.stop_trace()

    def save_json(self, name, data):
        """Extra data as <stroke>_<name>.json next to game.json (noted in the stroke)."""
        s = self._current()
        filename = f'{s["number"]:02d}_{name}.json'
        with open(os.path.join(self.dir, filename), 'w') as f:
            json.dump(jsonable(data), f, indent=1)
        s.setdefault('files', []).append(filename)
        self._save()
        return filename

    def finish(self, **result):
        result.setdefault('duration', self._now())
        self.data['result'] = result
        self._save()


LAST = None        # the GameRecord made most recently (for guard_last)


@contextlib.contextmanager
def guard_last():
    """Around a script's run_node(): if it ends with an error or Ctrl-C, record
    it in the last GameRecord made (as GameRecord.guard does), then raise it."""
    try:
        yield
    except BaseException as e:
        rec = LAST
        if rec is not None:
            kind = 'interrupted' if isinstance(e, KeyboardInterrupt) else 'error'
            try:
                rec.event('exception', kind=kind, error=repr(e), traceback=traceback.format_exc())
                if rec.data.get('result') is None:
                    rec.finish(result=kind, error=repr(e))
            except Exception:
                pass
        raise
    finally:
        if LAST is not None:
            LAST.stop_trace()


def load(folder):
    """The game.json data of a game folder (as dicts and lists)."""
    with open(os.path.join(folder, GAME_FILE)) as f:
        return json.load(f)


def load_grid(folder, name='obstacles'):
    """(static, seen, origin, resolution) from a saved grid, or None. A game
    saves one per stroke (NN_obstacles.npz): with the default name and no
    obstacles.npz, the last stroke's."""
    path = os.path.join(folder, f'{name}.npz')
    if name == 'obstacles' and not os.path.exists(path):
        per_stroke = sorted(f for f in os.listdir(folder) if f.endswith('_obstacles.npz')) \
            if os.path.isdir(folder) else []
        if per_stroke:
            path = os.path.join(folder, per_stroke[-1])
    if not os.path.exists(path):
        return None
    d = np.load(path)
    return d['static'], d['seen'], tuple(d['origin']), float(d['resolution'])
