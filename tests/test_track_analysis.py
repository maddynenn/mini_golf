"""Tests for the track jumpiness analysis (devtools/track_analysis.py, scripts/analyze_tracks.py)."""
import math
import os
import sys

import numpy as np
import pytest

ta = pytest.importorskip('mini_golf.devtools.track_analysis')
tracker = pytest.importorskip('mini_golf.perception.tracker')

REPO = os.path.join(os.path.dirname(__file__), '..')


def synthetic(rng, k=0.06, s0=0.01, head_follows=True, n=120, robot=(0.0, 0.0)):
    """A roll away from the robot with the head turning at varying speed; each
    point's noise per axis has sd sqrt(s0^2 + (k * head speed * range)^2)."""
    pts, head = [], []
    for i in range(n):
        t = i / 15
        d = min(3.0, 1.0 + 1.2 * t - 0.2 * t * t)
        x, y = robot[0] + d, robot[1] + 0.3 * d
        vp = abs(math.sin(i / 7)) * 1.5                      # 0-1.5 rad/s
        rng_m = math.hypot(x - robot[0], y - robot[1])
        if head_follows:
            sd = math.sqrt(s0 ** 2 + (k * vp * rng_m) ** 2)
        else:
            sd = 0.06                                        # jumpy, whatever the head does
        pts.append((t, x + rng.normal(0, sd), y + rng.normal(0, sd)))
        head.append((t, 0.1, -0.7, vp, 0.0, sd))
    return ta.TrackData('synthetic', pts, head, robot)


def test_fit_recovers_the_head_motion_noise():
    rng = np.random.default_rng(1)
    rows = sum((ta.residuals(synthetic(rng)) for _ in range(8)), [])
    s = ta.summarise(rows)
    s0, k, n = s['fit']
    assert n > 500
    # the running median soaks up a little of the noise: within ~25 %
    assert k == pytest.approx(0.06, rel=0.25)
    assert s['corr'] > 0.2
    assert any('suggest tracker.HEAD_MOTION_SIGMA' in line for line in ta.report(s))


def test_jumps_that_dont_follow_the_head_are_reported_as_such():
    rng = np.random.default_rng(2)
    rows = sum((ta.residuals(synthetic(rng, head_follows=False)) for _ in range(8)), [])
    lines = ta.report(ta.summarise(rows))
    assert any('look elsewhere' in line for line in lines), lines


def test_along_and_across_the_line_of_sight():
    # noise only sideways to a roll straight away from the robot: all "across"
    pts = [(i / 15, 1.0 + 0.1 * i, (0.05 if i % 2 else -0.05)) for i in range(40)]
    rows = ta.residuals(ta.TrackData('side', pts, [], (0.0, 0.0)))
    s = ta.summarise(rows)
    assert s['rms_across'] > 5 * s['rms_along']
    assert any('no head data' in line for line in ta.report(s))


def test_load_a_game_log_and_a_csv(tmp_path):
    record = pytest.importorskip('mini_golf.game.record')
    rng = np.random.default_rng(3)
    td = synthetic(rng)
    rec = record.GameRecord('calibration', base_dir=str(tmp_path), settings={})
    rec.stroke(stance=(0.0, 0.0, 0.0))
    rec.track(tracker.Track('stopped', td.points, td.points[-1][1:], (0, 0), td.points[-1][1:], 8.0,
                            td.head))
    loaded = ta.load([str(tmp_path)])
    assert len(loaded) == 1 and len(loaded[0].head) == len(loaded[0].points) == len(td.points)
    csv = tmp_path / 'track_x.csv'
    csv.write_text('# status stopped\nt,x,y\n' + ''.join(f'{t},{x},{y}\n' for t, x, y in td.points))
    c = ta.load([str(csv)])
    assert len(c) == 1 and c[0].head == [] and len(c[0].points) == len(td.points)


def test_script_runs_on_a_folder(tmp_path, capsys):
    record = pytest.importorskip('mini_golf.game.record')
    rng = np.random.default_rng(4)
    rec = record.GameRecord('calibration', base_dir=str(tmp_path), settings={})
    for _ in range(4):
        td = synthetic(rng)
        rec.stroke(stance=(0.0, 0.0, 0.0))
        rec.track(tracker.Track('stopped', td.points, td.points[-1][1:], (0, 0), td.points[-1][1:], 8.0,
                                td.head))
    sys.path.insert(0, os.path.join(REPO, 'scripts'))
    import analyze_tracks
    assert analyze_tracks.main([str(tmp_path), '--each', '--plot', str(tmp_path / 'p.png')]) == 0
    out = capsys.readouterr().out
    assert '4 tracks' in out and 'HEAD_MOTION_SIGMA' in out and (tmp_path / 'p.png').exists()
