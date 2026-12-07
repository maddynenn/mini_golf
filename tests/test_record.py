"""Tests for the game log (F5) and show_game.py."""
import json
import os
import sys
from collections import namedtuple

import numpy as np
import pytest

record = pytest.importorskip('mini_golf.game.record')
tracker = pytest.importorskip('mini_golf.perception.tracker')
obstacles = pytest.importorskip('mini_golf.world.obstacles')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

SETTINGS = {'use_map': False, 'world_frame': 'odom', 'target': (3.0, 0.0)}


def test_jsonable():
    P = namedtuple('P', 'x y')
    v = record.jsonable({'p': P(1, np.float64(2.5)), 'a': np.arange(3), 't': (1, 2),
                         'nan': float('nan'), 'n': np.int32(4)})
    assert v == {'p': {'x': 1, 'y': 2.5}, 'a': [0, 1, 2], 't': [1, 2], 'nan': None, 'n': 4}
    json.dumps(v)


def make_game(tmp_path):
    rec = record.GameRecord('test', base_dir=str(tmp_path), settings=SETTINGS)
    rec.stroke(ball=(0.0, -0.95), speed=2.0, stance=(0.0, 0.0, 0.0))
    track = tracker.Track('stopped', [(0.5, 1.0, -1.0), (1.0, 1.8, -1.05)], (1.8, -1.05), (0, 0),
                          (1.8, -1.05), 2.0)
    rec.track(track)
    rec.update(status='stopped', rest=track.predicted_rest)
    rec.image('before', np.zeros((10, 10, 3), np.uint8))
    g = obstacles.ObstacleGrid.empty((0, 0), size=4.0)
    g.add_points([(1.0, 1.0)], now=0.0)
    rec.grid(g)
    rec.event('something', where=(1, 2))
    rec.help('ball stuck', answer='')
    rec.finish(result='stopped')
    return rec


def test_record_round_trip(tmp_path):
    rec = make_game(tmp_path)
    game = record.load(rec.dir)
    s = game['strokes'][0]
    assert s['number'] == 1 and s['ball'] == [0.0, -0.95] and s['track']['status'] == 'stopped'
    assert s['images'] == ['01_before.png'] and os.path.exists(os.path.join(rec.dir, '01_before.png'))
    assert game['events'][0]['stroke'] == 1 and game['help'][0]['reason'] == 'ball stuck'
    assert game['result']['result'] == 'stopped' and 'duration' in game['result']
    static, seen, origin, res = record.load_grid(rec.dir)
    assert seen.sum() == 1 and res == pytest.approx(0.05)


def test_load_grid_finds_the_last_strokes_map(tmp_path):
    ob = pytest.importorskip('mini_golf.world.obstacles')
    rec = record.GameRecord('game', base_dir=str(tmp_path), settings=SETTINGS)
    for n, size in ((1, 2.0), (2, 3.0)):
        rec.grid(ob.ObstacleGrid.empty((0.0, 0.0), size=size), name=f'{n:02d}_obstacles')
    static, _, _, res = record.load_grid(rec.dir)
    assert static.shape[0] * res == pytest.approx(3.0, abs=0.1)
    assert record.load_grid(rec.dir, '01_obstacles')[0].shape[0] * res == pytest.approx(2.0, abs=0.1)


def test_two_records_in_the_same_second_get_different_folders(tmp_path):
    a = record.GameRecord('x', base_dir=str(tmp_path), settings=SETTINGS)
    b = record.GameRecord('x', base_dir=str(tmp_path), settings=SETTINGS)
    assert a.dir != b.dir


def test_current_settings_has_the_course_and_models():
    s = record.current_settings()
    assert {'use_map', 'target_shape', 'swing_model', 'club_points'} <= set(s)


def test_settings_record_the_code_version_and_config_files():
    s = record.current_settings()
    assert s['git']['commit'] and isinstance(s['git']['changed'], list)
    assert set(s['config_files']) == {'course.yaml', 'club.yaml', 'swing_calibration.yaml'}
    assert 'use_map' in s['config_files']['course.yaml']


def test_show_game_summary_and_picture(tmp_path):
    show = pytest.importorskip('show_game')
    rec = make_game(tmp_path)
    game = record.load(rec.dir)
    lines = show.summary_lines(game)
    assert 'moved 1.80 m' in lines[1] and 'stopped' in lines[1]
    out = os.path.join(rec.dir, 'game.png')
    show.draw(rec.dir, game, out)
    assert os.path.getsize(out) > 1000


# --- debugging a run from its folder (log.txt, trace.csv, errors) ---

class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(('info', m))

    def warn(self, m):
        self.lines.append(('warn', m))

    def error(self, m):
        self.lines.append(('error', m))

    def debug(self, m):
        pass


def _node():
    from types import SimpleNamespace
    real = _Logger()
    js = SimpleNamespace(name=['joint_lift', 'wrist_extension'], position=[1.05, 0.2])
    return SimpleNamespace(get_logger=lambda: real, joint_state=js, mode=SimpleNamespace(data='position'),
                           get_robot_floor_pose_xya=lambda: ([1.0, 2.0, 0.5], None)), real


def test_capture_logs_tees_to_log_txt(tmp_path):
    rec = record.GameRecord('approach', base_dir=str(tmp_path), settings={})
    node, real = _node()
    rec.capture_logs(node)
    node.get_logger().info('hello')
    node.get_logger().warn('careful')
    assert real.lines == [('info', 'hello'), ('warn', 'careful')]          # still reaches the terminal
    text = open(os.path.join(rec.dir, 'log.txt')).read()
    assert 'INFO  hello' in text and 'WARN  careful' in text


def test_trace_writes_poses_and_joints(tmp_path):
    import time
    rec = record.GameRecord('approach', base_dir=str(tmp_path), settings={})
    node, _ = _node()
    rec.start_trace(node, 'odom', period=0.02)
    time.sleep(0.15)
    rec.stop_trace()
    rows = open(os.path.join(rec.dir, 'trace.csv')).read().strip().splitlines()
    assert rows[0].startswith('t,x,y,yaw,odom_x') and len(rows) >= 3
    last = rows[-1].split(',')
    assert last[1:4] == ['1.0000', '2.0000', '0.5000'] and last[7] == 'position' and last[8] == '1.0500'


def test_guard_records_ctrl_c_and_errors(tmp_path):
    rec = record.GameRecord('approach', base_dir=str(tmp_path), settings={})
    with pytest.raises(KeyboardInterrupt):
        with rec.guard():
            raise KeyboardInterrupt
    g = record.load(rec.dir)
    assert g['result']['result'] == 'interrupted'
    assert g['events'][-1]['what'] == 'exception' and 'KeyboardInterrupt' in g['events'][-1]['traceback']
    rec2 = record.GameRecord('search', base_dir=str(tmp_path), settings={})
    with pytest.raises(ValueError):
        with record.guard_last():
            raise ValueError('boom')
    assert record.load(rec2.dir)['result']['result'] == 'error'


def test_save_json(tmp_path):
    rec = record.GameRecord('approach', base_dir=str(tmp_path), settings={})
    rec.stroke()
    name = rec.save_json('lidar', {'points': [(1.0, 2.0)]})
    assert json.load(open(os.path.join(rec.dir, name))) == {'points': [[1.0, 2.0]]}


def test_log_copy_works_with_the_real_ros_logger(tmp_path):
    """R3: every approach run crashed with 'Logger severity cannot be changed
    between calls': rclpy refuses a different level from a line that logged
    before, and the copy sent every level through one line."""
    rclpy_logging = pytest.importorskip('rclpy.logging')
    from types import SimpleNamespace
    real = rclpy_logging.get_logger('test_log_copy')
    node = SimpleNamespace(get_logger=lambda: real)
    rec = record.GameRecord('approach', base_dir=str(tmp_path), settings={})
    rec.capture_logs(node)
    log = node.get_logger()
    for _ in range(2):
        log.info('an info line')
        log.warn('a warning')
        log.error('an error')
        log.debug('a debug line')
    text = open(os.path.join(rec.dir, 'log.txt')).read()
    assert text.count('INFO  an info line') == 2 and text.count('ERROR an error') == 2


def test_sim_logger_has_the_same_rule():
    fake = pytest.importorskip('mini_golf.devtools.sim.fake_node')
    log = fake.SimLogger('t')

    def one_line(level, msg):
        getattr(log, level)(msg)                # every level from this one line
    one_line('info', 'a')
    with pytest.raises(ValueError):
        one_line('warn', 'b')
