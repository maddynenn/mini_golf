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


# --- detection noise while the head turns (after R1) ---

def test_detection_sigma_grows_with_head_speed_and_range():
    assert tracker.detection_sigma(0.0, 2.0) == tracker.POS_SIGMA
    assert tracker.detection_sigma(1.0, 2.0) == pytest.approx(tracker.POS_SIGMA + 2 * tracker.HEAD_MOTION_SIGMA)
    assert tracker.detection_sigma(-1.0, 1.0) < tracker.detection_sigma(1.0, 2.0)


def test_image_time_is_now_minus_the_images_age():
    assert tracker.image_time(100.0, 5_000_000_000, 4_900_000_000) == pytest.approx(99.9)
    assert tracker.image_time(100.0, 5_000_000_000, 0) == 100.0            # no stamp
    assert tracker.image_time(100.0, 5_000_000_000, 5_100_000_000) == 100.0   # from the future
    assert tracker.image_time(100.0, 5_000_000_000, 1_000_000_000) == 100.0   # far too old


def jumpy_frames(path, seed=4, jump=0.25, every=4):
    """Like frames(), but every `every`th detection while the ball moves jumps
    sideways by about `jump` m (as R1's did while the head turned), and says so
    through its sigma, as the ROS tracker does from the head's speed."""
    rng = random.Random(seed)
    for k in range(int(20 * FPS)):
        t = 0.5 + k / FPS
        p, q = path(t), path(t + 0.05)
        moving = math.hypot(q[0] - p[0], q[1] - p[1]) > 0.005

        def detect(roi, p=p, k=k, moving=moving):
            if moving and k % every == 0:
                side = rng.choice((-1, 1)) * jump
                return (p[0] + rng.gauss(0, 0.01), p[1] + side, 0.3, ('head turning',))
            return (p[0] + rng.gauss(0, 0.01), p[1] + rng.gauss(0, 0.01), 0.02, ('head still',))
        yield t, detect


def test_jumpy_detections_are_trusted_less_and_logged():
    track = tracker.run_tracker(jumpy_frames(roll), (0.0, 0.0))
    assert track.status == 'stopped'
    assert track.predicted_rest == pytest.approx((true_rest(), 0.0), abs=0.03)
    assert len(track.head) == len(track.points)
    assert {h[0] for h in track.head} == {'head turning', 'head still'}


def test_lost_after_jumpy_detections_predicts_the_rest_only_with_their_sigma():
    """The ball goes out of sight at 1.2 m after jumpy detections. With each
    detection's own noise the predicted rest is close; with one fixed noise the
    jumps (and a jumpy first detection) give the filter a sideways velocity."""
    def hide(gen):
        for t, d in gen:
            yield t, (lambda roi, d=d, t=t: None if roll(t)[0] > 1.2 else d(roi))

    def fixed_sigma(gen):
        for t, d in gen:
            yield t, (lambda roi, d=d: (lambda r: None if r is None else r[:2])(d(roi)))

    rest = (true_rest(), 0.0)
    err = lambda tr: math.dist(tr.predicted_rest, rest)   # noqa: E731
    with_sigma = sorted(err(tracker.run_tracker(hide(jumpy_frames(roll, seed=s)), (0.0, 0.0)))
                        for s in range(10))
    fixed = sorted(err(tracker.run_tracker(fixed_sigma(hide(jumpy_frames(roll, seed=s))), (0.0, 0.0)))
                   for s in range(10))
    assert with_sigma[5] < 0.4 and with_sigma[-1] < 0.6
    assert fixed[5] > 1.0


def test_r4_a_still_decoy_beyond_the_shots_reach_is_never_taken_for_the_ball():
    """R4: the ball rolled out of sight; a piece of tape 3.6 m from the start stayed
    in view, beyond where the shot could go. Without max_reach the filter restarts on it (three still detections
    agree) and calls it stopped there; with it, the track is lost and its rest
    stays within the shot's reach."""
    tape = (0.5, 3.6)

    def gen():
        for t, d in frames(roll, hidden=lambda p: p[0] > 1.0):
            yield t, (lambda roi, d=d: d(roi) or (tape[0] + 0.005, tape[1]))
    reach = true_rest() + 0.5
    free = tracker.run_tracker(gen(), (0.0, 0.0))
    assert math.dist(free.predicted_rest, tape) < 0.1                 # the R4 failure
    track = tracker.run_tracker(gen(), (0.0, 0.0), max_reach=reach)
    assert math.dist(track.predicted_rest, tape) > 1.0
    assert math.dist(track.predicted_rest, (0.0, 0.0)) <= reach + 1e-6


def test_stops_at_the_robots_slow_frame_rate():
    """R4: 2.5-3.5 detections a second; the ball at rest must still count as stopped."""
    def slow():
        for k in range(int(20 * 3)):
            t = 0.5 + k / 3.0
            p = roll(t)
            yield t, (lambda roi, p=p: (p[0], p[1]))
    track = tracker.run_tracker(slow(), (0.0, 0.0))
    assert track.status == 'stopped' and track.duration < 1.5 / DECEL + 3.0


def test_clamp_reach():
    assert tracker.clamp_reach((3.0, 4.0), (0.0, 0.0), 2.5) == pytest.approx((1.5, 2.0))
    assert tracker.clamp_reach((1.0, 0.0), (0.0, 0.0), 2.5) == (1.0, 0.0)
    assert tracker.clamp_reach((9.0, 0.0), (0.0, 0.0), None) == (9.0, 0.0)
