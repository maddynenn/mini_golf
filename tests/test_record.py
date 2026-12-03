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


def test_two_records_in_the_same_second_get_different_folders(tmp_path):
    a = record.GameRecord('x', base_dir=str(tmp_path), settings=SETTINGS)
    b = record.GameRecord('x', base_dir=str(tmp_path), settings=SETTINGS)
    assert a.dir != b.dir


def test_current_settings_has_the_course_and_models():
    s = record.current_settings()
    assert {'use_map', 'target_shape', 'swing_model', 'club_points'} <= set(s)


def test_show_game_summary_and_picture(tmp_path):
    show = pytest.importorskip('show_game')
    rec = make_game(tmp_path)
    game = record.load(rec.dir)
    lines = show.summary_lines(game)
    assert 'moved 1.80 m' in lines[1] and 'stopped' in lines[1]
    out = os.path.join(rec.dir, 'game.png')
    show.draw(rec.dir, game, out)
    assert os.path.getsize(out) > 1000
