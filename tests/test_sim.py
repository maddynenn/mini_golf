"""Tests for the simulated robot (F3 basics): its physics, camera, lidar and TF,
and a few robot scripts run end to end against it (scripts/sim_run.py)."""
import math
import os
import subprocess
import sys

import numpy as np
import pytest

world_mod = pytest.importorskip('mini_golf.devtools.sim.world')
sensors = pytest.importorskip('mini_golf.devtools.sim.sensors')
rm = pytest.importorskip('mini_golf.devtools.sim.robot_model')
detector = pytest.importorskip('mini_golf.perception.ball_detector')

REPO = os.path.join(os.path.dirname(__file__), '..')


def run_until_still(w, dt=0.01, limit=30.0):
    t = 0.0
    while w.ball_moving() and t < limit:
        w.step(dt, t, False)
        t += dt
    return t


def test_ball_rolls_v_squared_over_2a():
    w = world_mod.World(ball=(0.0, 0.0), pin=None)
    w.roll_ball(1.2, 0.0)
    run_until_still(w)
    assert w.snapshot()['ball'][0] == pytest.approx(1.2 ** 2 / (2 * world_mod.ROLL_DECEL), abs=0.02)


def test_ball_bounces_off_a_wall_and_keeps_some_speed():
    w = world_mod.World(room=(-1.0, 1.0, -3.0, 3.0), ball=(0.0, 0.0), pin=None)
    w.roll_ball(1.5, 0.0)
    run_until_still(w)
    x = w.snapshot()['ball'][0]
    assert x < 1.0 - world_mod.BALL_RADIUS and 'bounce' in {e for _, e in w.events}


def test_ball_hitting_the_pin_counts_and_pushes_it():
    w = world_mod.World(ball=(0.0, 0.0), pin=(1.0, 0.0))
    w.roll_ball(1.5, 0.0)
    run_until_still(w)
    assert w.pin_hits == 1 and w.snapshot()['pin'][0] > 1.0


def test_club_strike_only_hits_a_ball_at_the_club_head():
    w = world_mod.World(ball=(1.0, 0.0), pin=None)
    assert not w.club_strike((1.2, 0.0), (2.0, 0.0), 0.0)
    assert w.club_strike((1.01, 0.0), (2.0, 0.0), 0.0)
    assert w.snapshot()['ball'][2] == pytest.approx(2.0 * world_mod.CLUB_HIT_GAIN)


def test_camera_shows_the_ball_where_the_detector_finds_it():
    """Render, then run the real detector maths on the picture: the ball comes
    back where it is (checks the head kinematics, the sideways camera and depth)."""
    w = world_mod.World(ball=(1.3, -0.3), pin=None)
    cam = rm.head_frames(-0.25, -0.75)['camera_color_optical_frame']
    bgr, depth = sensors.render_camera(w, cam)
    blobs = detector._find_ball_blobs(None, bgr, quiet=True)
    assert blobs, 'ball not in view'
    u, v, _ = blobs[0]
    z = depth[int(v), int(u)] / 1000.0
    p = cam @ np.array([(u - rm.CX) * z / rm.FX, (v - rm.CY) * z / rm.FY, z, 1.0])
    assert p[:2] == pytest.approx((1.3, -0.3), abs=0.03)


def test_lidar_sees_walls_and_the_pin():
    w = world_mod.World(room=(-2.0, 4.0, -3.0, 3.0), pin=(2.0, 0.0))
    r = sensors.lidar_ranges(w)
    a = -math.pi + np.arange(sensors.LIDAR_BEAMS) * 2 * math.pi / sensors.LIDAR_BEAMS
    # the laser faces backwards: laser angle pi (= -pi) looks along base +x
    ahead = r[np.argmin(np.abs(np.abs(a) - math.pi))]
    assert ahead == pytest.approx(2.0 - world_mod.pin_radius(0.1664) - 0.004, abs=0.01)
    behind = r[np.argmin(np.abs(a))]
    assert behind == pytest.approx(2.0 + 0.004, abs=0.01)


def sim_run(*args, timeout=240):
    env = dict(os.environ)
    out = subprocess.run([sys.executable, os.path.join(REPO, 'scripts', 'sim_run.py'), *args],
                         capture_output=True, text=True, timeout=timeout, env=env)
    return out.returncode, out.stdout + out.stderr


@pytest.mark.parametrize('args,expect', [
    (('run_detection.py', '--frame', 'base_link', '--n', '3'), 'seen on 3 of 3 frames'),
    (('run_tuck.py',), 'tucked=True'),
    (('--scenario', 'boxes', 'run_target_detection.py', '--at', '3.5', '0.0', '--n', '2'),
     'from camera+lidar'),
    (('--scenario', 'boxes', 'run_obstacle_map.py', '--seconds', '2', '--no-turn'),
     'cells marked by the lidar'),
    (('--scenario', 'boxes', 'go_to_goal.py', '3.0', '0.5', '0.0'), 'Reached goal'),
    (('--scenario', 'hit_check', 'run_hit_check.py', '--pin', '2.0', '0.0', '--rolls', '2', '--no-ask'),
     '0 wrong (0 false hits)'),     # a hit whose bounce the camera misses is (rightly) unsure
])
def test_scripts_run_against_the_sim(args, expect):
    # The hit check needs the ball's bounce off the pin on camera: at 5x time the
    # number of frames that catch it depends on the computer's load (then it is,
    # rightly, unsure). 3x keeps it steady.
    speed = '3' if 'run_hit_check.py' in args else '5'
    code, out = sim_run('--speed', speed, *args)
    assert code == 0, out[-2000:]
    assert expect in out, out[-2000:]


def test_fake_nav2_driving_through_an_unmarked_ball_is_caught():
    """go_to_goal.py doesn't mark the ball, and the lidar can't see it: driving
    through it is recorded (the game must mark it: navigation/ball_obstacle.py)."""
    code, out = sim_run('--speed', '5', '--ball', '1.2', '-0.4', 'go_to_goal.py', '2.4', '-0.8', '0.0')
    assert code == 0, out[-2000:]
    assert "base touched ball" in out, out[-1000:]



APPROACH = ('run_approach.py', '--ball', '1.5', '-1.0', '--target', '3.5', '0.0')


def _events(out):
    return out.rsplit('events', 1)[-1]


def test_approach_lines_up_with_nav2_and_show_never_touches_the_ball():
    code, out = sim_run('--speed', '5', '--scenario', 'approach', *APPROACH, '--driver', 'nav2', '--show',
                        timeout=400)
    assert code == 0, out[-2000:]
    assert 'Lined up in' in out, out[-2000:]
    assert 'hit' not in _events(out) and 'base touched ball' not in out, out[-500:]


def test_approach_then_swing_hits_the_ball():
    code, out = sim_run('--speed', '5', '--scenario', 'approach', *APPROACH, '--check', '--swing', '2.0',
                        timeout=400)
    assert code == 0, out[-2000:]
    assert 'pre-swing check: ok' in out and 'Swing: swung' in out, out[-2000:]
    assert "'hit'" in _events(out), out[-500:]


def test_box_in_the_swing_arc_is_caught_before_driving():
    """G2's stance check sees the box on the lidar map and doesn't drive."""
    code, out = sim_run('--speed', '5', '--scenario', 'arc_box', *APPROACH, timeout=400)
    assert 'Stance: an obstacle in the swing arc' in out and 'Not driving' in out, out[-2000:]
    assert 'robot (0.000, 0.000' in out, out[-300:]


def test_box_in_the_swing_arc_calls_the_swing_off():
    """Without the stance check, N5 still refuses at the last moment."""
    code, out = sim_run('--speed', '5', '--scenario', 'arc_box', *APPROACH, '--swing', '2.0',
                        '--no-stance-check', timeout=400)
    assert 'swing arc' in out and 'called off by the pre-swing check' in out, out[-2000:]
    assert 'hit' not in _events(out), out[-500:]



def test_search_drives_to_see_a_ball_behind_a_box():
    code, out = sim_run('--speed', '5', '--scenario', 'search_hidden', 'run_search.py', '--hint', '2.7', '0.0',
                        '--driver', 'nav2', '--no-ask', timeout=400)
    assert code == 0 and 'how: viewpoint' in out, out[-2000:]
    assert 'base touched ball' not in out


def test_search_away_from_the_hint_falls_back_to_the_sweep():
    code, out = sim_run('--speed', '5', '--scenario', 'search_open', 'run_search.py', '--hint', '2.0', '1.2',
                        '--no-ask', timeout=400)
    assert code == 0 and 'how: sweep' in out, out[-2000:]


def test_search_asks_for_help_when_the_ball_is_nowhere():
    code, out = sim_run('--speed', '5', '--scenario', 'empty', 'run_search.py', '--hint', '2.0', '0.5',
                        '--no-drive', '--pin', '3.5', '0.0', timeout=600)
    assert 'HELP NEEDED' in out and 'how: help' in out, out[-2000:]



# R2's 3.7: the pin in view, white scraps on the floor, a --ball 30 cm off

def test_approach_ignores_the_pin_in_view():
    code, out = sim_run('--speed', '5', '--scenario', 'approach_pin', 'run_approach.py', '--target', '2.5',
                        '0.0', '--check', timeout=400)
    assert 'Lined up in' in out and 'pre-swing check: ok' in out, out[-2000:]
    assert 'base touched ball' not in out


def test_approach_stops_when_several_ball_like_things_are_in_view():
    code, out = sim_run('--speed', '5', '--scenario', 'approach_r2', 'run_approach.py', '--target', '2.5',
                        '0.0', timeout=400)
    assert 'ball-like things in view' in out and 'Not driving' in out, out[-2000:]
    assert 'robot (0.000, 0.000' in out


def test_approach_checks_a_wrong_ball_hint_with_the_camera():
    """--ball 30 cm off (as in R2): the camera finds the real ball near it, the
    robot lines up on that, ignores the scraps, and never touches the ball."""
    code, out = sim_run('--speed', '5', '--scenario', 'approach_r2', 'run_approach.py', '--target', '2.5',
                        '0.0', '--ball', '1.5', '-1.0', '--check', timeout=400)
    import re
    m = re.search(r'Ball checked: at \(([-\d.]+), ([-\d.]+)\)', out)
    assert m and 'Lined up in' in out, out[-2000:]
    assert math.dist((float(m.group(1)), float(m.group(2))), (1.5, -0.7)) < 0.03, m.group(0)
    assert 'base touched ball' not in out and 'hit' not in _events(out)



def test_approach_keeps_the_arm_tucked_while_it_looks():
    """R3: the arm, extended during the approach, hid the ball at the last looks.
    Now the extension is only chosen; the arm stays at the tucked 0.2 m (the
    trace) until the swing, which extends it to the chosen value."""
    import csv
    import glob
    code, out = sim_run('--speed', '5', '--scenario', 'approach_pin', 'run_approach.py', '--target', '2.5',
                        '0.0', timeout=400)
    assert 'Lined up in' in out, out[-2000:]
    folder = max(glob.glob(os.path.join(REPO, 'output', 'games', '*_approach')), key=os.path.getmtime)
    ext = [float(r['wrist_extension']) for r in csv.DictReader(open(os.path.join(folder, 'trace.csv')))
           if r['wrist_extension']]
    assert ext and max(ext) <= 0.21, max(ext)


# G4: one stroke end to end, with shots like the robot's (R2's calibration)

def _stroke(scenario, *args, speed='3'):
    return sim_run('--speed', speed, '--scenario', scenario, 'run_stroke.py', '--no-ask', *args, timeout=900)


def test_stroke_in_the_open_swings_tracks_and_judges():
    code, out = _stroke('stroke_open', '--target', '2.5', '0.0')
    assert 'Lined up in' in out and 'pre-swing check: ok' in out, out[-3000:]
    assert 'track: ' in out and 'hit check:' in out, out[-3000:]
    touched = "'pin_hit'" in _events(out)
    # never wrong: a HIT only if it touched, a MISS only if it didn't. (A touch whose
    # bounce the camera misses is, rightly, UNSURE: the person would be asked.)
    assert not ('Stroke 1: HIT' in out and not touched), out[-800:]
    assert not ('Stroke 1: MISS' in out and touched), out[-800:]
    assert 'base touched ball' not in out


def test_stroke_round_a_box_lays_up_closer():
    import re
    code, out = _stroke('stroke_box', '--target', '3.0', '-0.6')
    assert 'Stroke 1:' in out and 'base touched ball' not in out, out[-3000:]
    m = re.search(r'sim: exit code \d+; ball \(([-\d.]+), ([-\d.]+)\)', out)
    assert m, out[-500:]
    ball = (float(m.group(1)), float(m.group(2)))
    assert math.dist(ball, (3.0, -0.6)) < 1.2                     # from 2.0 m, round the box


def test_stroke_dry_run_lines_up_without_swinging():
    code, out = _stroke('stroke_open', '--target', '2.5', '0.0', '--dry-run', speed='5')
    assert 'Stroke 1: LINED UP' in out and 'downswing' not in out, out[-2000:]


def test_stroke_stuck_ball_is_played_anyway():
    # R5: no help asked; the forced shot is lined up (the pre-swing check still
    # calls the swing off when the wall is in the club's arc)
    code, out = _stroke('stroke_stuck', '--target', '3.0', '0.0', '--ball', '1.2', '-1.44', speed='5')
    assert 'swinging regardless' in out and 'HELP NEEDED' not in out, out[-2000:]
    assert 'Lined up in' in out, out[-2000:]


# G5: the whole hole

def _game(scenario, *args, speed='3'):
    return sim_run('--speed', speed, '--scenario', scenario, 'play.py', '--no-ask', *args, timeout=1500)


def test_game_plays_strokes_until_the_pin_is_touched():
    import re
    code, out = _game('stroke_far', '--target', '4.5', '0.5', '--max-strokes', '4')
    m = re.search(r'Game over: (\S+(?: \S+)?) after (\d+) stroke', out)
    assert m, out[-3000:]
    assert 'Traceback' not in out and 'base touched ball' not in out, out[-3000:]
    touched = "'pin_hit'" in _events(out)
    assert not (m.group(1) == 'HIT' and not touched), out[-1500:]         # never a false hit
    assert len(re.findall(r'Game: stroke \d+:', out)) == int(m.group(2))
    if m.group(1) != 'HIT':                                              # it played on after misses
        assert int(m.group(2)) >= 2 or 'STOPPED' in m.group(1), out[-1500:]


def test_game_one_stroke():
    code, out = _game('stroke_open', '--target', '2.5', '0.0', '--one-stroke')
    assert 'after 1 stroke(s)' in out and 'Game: stroke 2' not in out, out[-2000:]


def test_stroke_replans_when_the_pre_swing_check_finds_a_box_the_first_look_missed():
    """R4: the lidar sees the box only from close by; the pre-swing check finds it in
    the swing arc, the stroke adds the lidar's view from there, plans again and swings
    from the new stance (never touching the ball)."""
    code, out = sim_run('--speed', '3', '--scenario', 'stroke_close_box', 'run_stroke.py', '--target',
                        '2.5', '0.4', '--no-ask', timeout=590)
    assert code == 0, out[-2000:]
    assert 'something is in the swing arc' in out and 're-plan 1 of' in out, out[-2000:]
    assert out.count('pre-swing check: ok') >= 1, out[-2000:]
    assert 'Stroke 1: FAILED' not in out and 'base touched ball' not in out, out[-2000:]


# R4: tape and small white things on the floor, taken for the ball

def test_hit_check_ignores_tape_on_the_floor():
    code, out = sim_run('--speed', '3', '--scenario', 'hit_check_tape', 'run_hit_check.py', '--pin', '2.0',
                        '0.0', '--rolls', '3', '--no-ask', timeout=400)
    assert 'decoys: ignoring from now on' in out and '(0 false hits)' in out, out[-2000:]


def test_game_with_tape_on_the_floor_never_tracks_the_tape():
    import re
    code, out = _game('stroke_tape', '--target', '2.5', '0.0', '--ball', '1.5', '-0.7', '--max-strokes', '2')
    assert 'decoys: ignoring from now on (3.1' in out, out[-3000:]
    for x, y in re.findall(r'track: \w+ after [\d.]+ s, \d+ sightings; last seen \(([-\d.]+), ([-\d.]+)\)', out):
        assert math.dist((float(x), float(y)), (3.1, 0.5)) > 0.2, out[-2000:]
    touched = "'pin_hit'" in _events(out)
    assert not ('Game over: HIT' in out and not touched), out[-1500:]


def test_the_terminal_shows_no_pose_matrices_or_head_moves():
    code, out = _stroke('stroke_open', '--target', '2.5', '0.0', '--dry-run', speed='5')
    assert 'robot_to_odom_mat' not in out and 'move_to_pose:' not in out and 'find_ball: blob' not in out
    assert 'Stroke 1: LINED UP' in out, out[-1500:]


# The real-course mode against the fake AMCL (N6)

def test_check_localization_passes_and_fails_on_the_fake_amcl():
    code, out = sim_run('--speed', '5', '--course', 'check_localization.py', timeout=200)
    assert code == 0 and 'LOCALIZED' in out, out[-1500:]
    code, out = sim_run('--speed', '5', '--course', '--amcl-error', '0.8', '0.3', '0.35',
                        'check_localization.py', timeout=200)
    assert code == 1 and 'NOT LOCALIZED' in out, out[-1500:]


def test_n6_a_game_on_the_course_finds_amcl_lost_between_strokes():
    """AMCL loses the robot during the first stroke's drive: the check before the
    next stroke finds it, asks for the 2D Pose Estimate, and the game goes on."""
    code, out = sim_run('--speed', '3', '--scenario', 'course_lost', 'play.py', '--target', '4.5', '0.5',
                        '--max-strokes', '3', timeout=1500)
    assert 'sim amcl: lost after' in out, out[-3000:]
    assert 'HELP NEEDED: not localized' in out, out[-3000:]
    assert 'Game: stroke 2:' in out and 'Traceback' not in out, out[-3000:]
    assert 'base touched ball' not in out


def test_n6_without_a_person_the_game_stops_when_not_localized():
    code, out = sim_run('--speed', '3', '--scenario', 'course_lost', 'play.py', '--target', '4.5', '0.5',
                        '--max-strokes', '3', '--no-ask', timeout=1500)
    assert 'Game over: STOPPED' in out and '(not localized)' in out, out[-2000:]
