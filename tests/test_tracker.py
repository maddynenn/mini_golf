"""Tests for tracking the ball after the swing (P4), on simulated rolls."""
import math
import random

import pytest

tracker = pytest.importorskip('mini_golf.perception.tracker')

FPS = 15.0
DECEL = tracker.DECEL


def roll(t, v0=1.5, decel=DECEL, start=(0.0, 0.0), heading=0.0, wall_x=None):
    """Ball position t s after it was hit: straight roll, slowing at decel; if
    wall_x is given it bounces back off a wall at that x (keeping half its speed)."""
    t_stop = v0 / decel
    t = min(t, t_stop)
    d = v0 * t - decel * t * t / 2
    x, y = start[0] + d * math.cos(heading), start[1] + d * math.sin(heading)
    if wall_x is not None and x > wall_x:
        # time and speed at the wall, then roll back at half that speed
        dw = wall_x - start[0]
        tw = (v0 - math.sqrt(v0 * v0 - 2 * decel * dw)) / decel
        vw = (v0 - decel * tw) * 0.5
        tb = min(t - tw, vw / decel) if t > tw else 0.0
        x = wall_x - (vw * tb - decel * tb * tb / 2)
    return (x, y)


def frames(path, hidden=lambda p: False, delay=0.5, seconds=20.0, noise=0.01, seed=1, misses=0.0):
    """(t, detect) frames: detect returns the ball's position with noise, or None
    if hidden or randomly missed. Starts `delay` s after the hit (the downswing)."""
    rng = random.Random(seed)
    for k in range(int(seconds * FPS)):
        t = delay + k / FPS
        p = path(t)

        def detect(roi, p=p):
            if hidden(p) or rng.random() < misses:
                return None
            return (p[0] + rng.gauss(0, noise), p[1] + rng.gauss(0, noise))
        yield t, detect


def true_rest(v0=1.5, decel=DECEL):
    return v0 * v0 / (2 * decel)


def test_straight_roll_stops_where_it_really_stopped():
    track = tracker.run_tracker(frames(roll), (0.0, 0.0))
    assert track.status == 'stopped'
    assert track.predicted_rest == pytest.approx((true_rest(), 0.0), abs=0.03)
    assert track.duration < 1.5 / DECEL + tracker.STOP_TIME + 1.0


def test_roll_with_missed_frames_and_a_short_gap():
    hidden = lambda p: 1.0 < p[0] < 1.4      # noqa: E731  (behind a narrow post)
    track = tracker.run_tracker(frames(roll, hidden=hidden, misses=0.2), (0.0, 0.0))
    assert track.status == 'stopped'
    assert track.predicted_rest[0] == pytest.approx(true_rest(), abs=0.04)


def test_ball_lost_behind_an_obstacle_predicts_where_it_stops():
    hidden = lambda p: p[0] > 1.5            # noqa: E731
    track = tracker.run_tracker(frames(roll, hidden=hidden), (0.0, 0.0))
    assert track.status == 'lost'
    assert track.last_seen[0] == pytest.approx(1.5, abs=0.1)
    assert track.predicted_rest[0] == pytest.approx(true_rest(), abs=0.4)
    assert track.last_velocity[0] > 0.5


def test_bounce_off_a_wall_is_followed():
    path = lambda t: roll(t, v0=1.8, wall_x=2.0)     # noqa: E731
    track = tracker.run_tracker(frames(path), (0.0, 0.0))
    assert track.status == 'stopped'
    assert track.predicted_rest[0] == pytest.approx(path(100.0)[0], abs=0.05)
    assert max(x for _, x, _ in track.points) > 1.9


def test_a_missed_ball_stops_where_it_was():
    track = tracker.run_tracker(frames(lambda t: (0.5, 0.2)), (0.5, 0.2))
    assert track.status == 'stopped'
    assert track.duration >= tracker.MIN_TRACK_TIME
    assert track.predicted_rest == pytest.approx((0.5, 0.2), abs=0.02)


def test_wait_for_motion_ignores_a_still_ball_until_it_is_rolled():
    def path(t):                     # sits still for 5 s, then is rolled by hand
        return (1.0, 0.0) if t < 5.0 else roll(t - 5.0, v0=0.8, start=(1.0, 0.0), heading=math.pi / 2)
    track = tracker.run_tracker(frames(path, delay=0.0), (1.0, 0.0), wait_for_motion=True)
    assert track.status == 'stopped' and track.duration > 5.0
    assert track.predicted_rest == pytest.approx((1.0, 0.8 ** 2 / (2 * DECEL)), abs=0.03)


def test_false_detections_far_away_are_ignored():
    def path_with_glare(t):
        return roll(t)
    base = frames(path_with_glare)

    def glare_frames():
        for k, (t, detect) in enumerate(base):
            if k % 4 == 2:                       # every 4th frame sees glare 1.5 m off to the side
                yield t, (lambda roi: (1.0, 1.5))
            else:
                yield t, detect
    track = tracker.run_tracker(glare_frames(), (0.0, 0.0))
    assert track.status == 'stopped'
    assert track.predicted_rest == pytest.approx((true_rest(), 0.0), abs=0.04)


def test_follow_gets_the_ball_position():
    seen = []
    tracker.run_tracker(frames(roll, seconds=2.0), (0.0, 0.0), follow=seen.append)
    assert seen and seen[-1][0] > 0.5


def test_never_seen_is_a_timeout_at_the_start():
    track = tracker.run_tracker(frames(roll, hidden=lambda p: True, seconds=3.0), (0.0, 0.0),
                                timeout=2.0)
    assert track.status == 'timeout' and track.points == []
    assert track.predicted_rest == (0.0, 0.0)


def test_predicted_rest_and_is_stopped():
    rest, t = tracker.predicted_rest((1.0, 0.0), (0.0, 0.8), decel=0.4)
    assert rest == pytest.approx((1.0, 0.8)) and t == pytest.approx(2.0)
    pts = [(0.1 * k, 1.0 + 0.001 * k, 0.0) for k in range(20)]
    assert tracker.is_stopped(pts, 1.9)
    assert not tracker.is_stopped([(0.1 * k, 0.1 * k, 0.0) for k in range(20)], 1.9)


def test_speeds_between_points():
    assert tracker.speeds([(0.0, 0.0, 0.0), (0.5, 0.3, 0.4)]) == pytest.approx([1.0])
