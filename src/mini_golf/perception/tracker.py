"""Tracking the ball after the swing: follow it with the head, decide when it
has stopped, and remember where it was last seen if it disappears.

    aim_before_swing(node, ball, direction, frame)   point the head ahead along
                                                      the shot, before the downswing
    track_shot(node, start, frame, ...)               follow the ball until it stops
                                                      or is lost -> Track
    BallFilter                                        constant-velocity Kalman filter
    run_tracker(frames, start, ...)                   the tracking loop, no ROS

Timing with the arm: the driver runs one goal at a time, and a new goal (a head
move) takes over from a running one (an arm move), whose blocking call then
returns early. So tracking runs after the downswing has finished and before the
club is raised and tucked: swing.swing(node, after_downswing=...) calls it
there. The head is aimed ahead along the shot before the downswing so the first
frames see the ball leave.

"Stopped" is decided from the detections, not the filter's speed: over the last
STOP_TIME, at least STOP_MIN_POINTS detections all within STOP_DIST of their
mean. It can only happen once the ball has moved MOVE_DIST from where it
started, or after MIN_TRACK_TIME (a missed ball stays where it was).

Detection noise grows while the head turns (R1: points jumped 10-40 cm, mostly
across the line of sight, more while the ball and head moved; 5.7 cm rms across
against 3.4 cm along it). So each detection carries its own noise: POS_SIGMA,
plus HEAD_MOTION_SIGMA per rad/s of head speed per metre of range, and the
filter trusts it that much. Points are timed by their image's timestamp, not by
when they were processed. Each accepted point also records the head's angles
and speeds (Track.head), so robot logs can show what the jumps come from.

Decoys (R4): tape or a small white object in view, once the ball was lost,
was taken as the ball (three detections of a still thing agree with each
other, so the filter restarted on it). So: remembered decoys are excluded from
the detection (perception/decoys.py); with max_reach (how far the shot can
roll, from its speed) nothing further than that from the start is accepted,
and a predicted rest is kept within it.

Starting late (R4): tracking began ~2 s after impact (the downswing counted as
done at the end of the follow-through, then a 1 s settle), when the ball had
rolled 0.7-1.9 m. Now the stroke starts track_shot at impact, in a thread, with
head_ready unset: it watches with the head where aim_before_swing put it, and
follows the ball once the downswing is over (a head goal would take over from
the wrist's).

"Lost": no detection for long enough that the ball must have stopped
(LOST_MIN_TIME, or the predicted time to stop from its last speed plus
LOST_MARGIN). The track then gives the last place it was seen, how fast it was
going, and the predicted rest position (rolling deceleration DECEL, to be
measured in M4).
"""
import math
import time
from collections import namedtuple

import numpy as np

from mini_golf.perception import ball_detector, head

# --- Filter ---
POS_SIGMA = 0.02            # m, detection noise with the head still. R2's tracks were
                            # quieter (~0.4-0.8 cm round a running median), but a smaller
                            # value tightens the gate enough to drop the points just after
                            # a bounce off the pin (P5 then misses the bounce): kept at 2 cm
HEAD_MOTION_SIGMA = 0.031   # m of extra noise per rad/s of head speed per m of range
                            # (R2, analyze_tracks.py on the calibration: correlation 0.67)
MAX_IMAGE_AGE = 0.5         # s, an image older than this is timed as now (clock trouble)
ACCEL_SIGMA = 3.0           # m/s^2, how hard the velocity may change between frames (bounces)
GATE = 13.8                 # Mahalanobis^2 gate (chi-square, 2 dof, 99.9%): jumps beyond are rejected
DECEL = 0.4                 # m/s^2, rolling deceleration. Placeholder: measure in M4

# --- Tracking ---
STOP_TIME = 1.5             # s
STOP_DIST = 0.03            # m
STOP_MIN_POINTS = 3         # R4: the robot tracks at 2.5-3.5 frames/s, so 5 in 1 s never
STOP_MIN_SPAN = 1.0         # happened (every stroke waited for TIMEOUT); 3 spread over 1 s
MOVE_DIST = 0.05            # m from the start before "stopped" can count...
MIN_TRACK_TIME = 3.0        # s ...or after this long
LOST_MIN_TIME = 1.5         # s without a detection before "lost" can count
LOST_MARGIN = 1.0           # s added to the predicted time to stop
MAX_PREDICT = 6.0           # m, cap on the predicted roll distance
TIMEOUT = 30.0              # s for the whole track
ROI_HALF = 60               # px, half-size of the search window around the predicted pixel
WIDEN_AFTER = 3             # frames without a detection before searching the whole image
AIM_AHEAD = 1.0             # m along the shot to point the head before the downswing
MAX_FIRST_DIST = 4.0        # m, the first detection must be this close to the start
FIRST_VELOCITY_SIGMA = 3.0  # m/s, the speed is unknown at the first detection
REACQUIRE = 3               # rejected detections in a row that agree -> restart the filter
REACQUIRE_STEP = 5.0        # m/s, the most a ball can move between them

Track = namedtuple('Track', 'status points last_seen last_velocity predicted_rest duration head',
                   defaults=((),))
# status: 'stopped' (seen at rest), 'lost' (out of sight long enough to have
# stopped) or 'timeout'. points: [(t, x, y), ...] accepted detections (t from the
# start). last_seen: (x, y) of the last detection. last_velocity: (vx, vy) from
# the filter then. predicted_rest: where it stopped if 'stopped', else where it
# should have from last_seen and last_velocity. duration: s. head: per accepted
# point, whatever detect() reported beyond the position (the ROS tracker: (t, pan,
# tilt, pan speed, tilt speed, sigma)), or ().


class BallFilter:
    """Constant-velocity Kalman filter on (x, y, vx, vy)."""

    def __init__(self, x, y, t, velocity=(0.0, 0.0), velocity_sigma=0.5,
                 pos_sigma=POS_SIGMA, accel_sigma=ACCEL_SIGMA):
        """pos_sigma: the first detection's noise (m); later detections default to
        POS_SIGMA unless update() is given theirs."""
        self.s = np.array([x, y, velocity[0], velocity[1]], float)
        vv = velocity_sigma ** 2
        self.P = np.diag([pos_sigma ** 2, pos_sigma ** 2, vv, vv])
        self.t = t
        self.r = POS_SIGMA ** 2
        self.q = accel_sigma ** 2

    def predict(self, t):
        dt = max(0.0, t - self.t)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.s = F @ self.s
        self.P = F @ self.P @ F.T + g @ g.T * self.q
        self.t = t

    def update(self, x, y, t, gate=GATE, sigma=None):
        """Predict to t and fuse a detection (noise sigma m, default the
        filter's). False (state unchanged after the prediction) if it is too
        far from the prediction to be the same ball."""
        self.predict(t)
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        innov = np.array([x, y]) - H @ self.s
        r = self.r if sigma is None else sigma * sigma
        S = H @ self.P @ H.T + np.eye(2) * r
        if innov @ np.linalg.solve(S, innov) > gate:
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.s = self.s + K @ innov
        self.P = (np.eye(4) - K @ H) @ self.P
        return True

    @property
    def position(self):
        return (float(self.s[0]), float(self.s[1]))

    @property
    def velocity(self):
        return (float(self.s[2]), float(self.s[3]))

    def position_at(self, t):
        """Predicted position at t without changing the filter (no deceleration)."""
        dt = max(0.0, t - self.t)
        return (float(self.s[0] + self.s[2] * dt), float(self.s[1] + self.s[3] * dt))


def predicted_rest(position, velocity, decel=DECEL, max_distance=MAX_PREDICT):
    """Where a ball at position rolling at velocity stops, and in how many seconds."""
    speed = math.hypot(*velocity)
    if speed < 1e-6:
        return tuple(position), 0.0
    d = min(speed * speed / (2 * decel), max_distance)
    return ((position[0] + velocity[0] / speed * d, position[1] + velocity[1] / speed * d),
            speed / decel)


def is_stopped(points, now, stop_time=STOP_TIME, stop_dist=STOP_DIST, min_points=STOP_MIN_POINTS,
               min_span=STOP_MIN_SPAN):
    """True if the detections [(t, x, y), ...] over the last stop_time are all
    within stop_dist of their mean (and there are at least min_points, spread
    over at least min_span seconds)."""
    window = [(t, x, y) for t, x, y in points if t >= now - stop_time]
    if len(window) < min_points or window[-1][0] - window[0][0] < min_span:
        return False
    recent = [(x, y) for _, x, y in window]
    mx = sum(p[0] for p in recent) / len(recent)
    my = sum(p[1] for p in recent) / len(recent)
    return all(math.hypot(x - mx, y - my) <= stop_dist for x, y in recent)


def clamp_reach(point, start, max_reach):
    """point, moved towards start if it is more than max_reach from it."""
    if max_reach is None:
        return tuple(point)
    d = math.dist(point, start)
    if d <= max_reach or d < 1e-9:
        return tuple(point)
    f = max_reach / d
    return (start[0] + (point[0] - start[0]) * f, start[1] + (point[1] - start[1]) * f)


def run_tracker(frames, start, follow=None, decel=DECEL, timeout=TIMEOUT,
                wait_for_motion=False, max_reach=None, ignore=(), ignore_radius=0.03):
    """The tracking loop, without ROS.

    frames: iterator of (t, detect) per camera frame, t in s; detect(roi_center)
        returns the ball (x, y) or None; roi_center is the predicted position to
        search around, or None to search the whole image. detect may also return
        (x, y, sigma, info): the detection's noise (m) and anything to keep with
        the point (Track.head).
    start: the ball's (x, y) before it moved. follow(position): called with where
        to point the head. wait_for_motion: never call it stopped before it has
        moved MOVE_DIST (for hand-rolled tests that may start late).
    max_reach: the most the ball can be from start (m; None: no limit):
        detections further away are ignored, predicted rests kept within it.
    ignore: places [(x, y)] where a detection is something still that isn't the
        ball (perception/decoys.pin_slivers), within ignore_radius.

    The filter starts at the first detection within MAX_FIRST_DIST of start
    (by the first frame after the downswing the ball may already be well on its
    way). Detections the filter rejects are kept: REACQUIRE of them in a row
    that agree with each other (a bounce, or a missed sharp turn) restart it.
    """
    f = None
    points, rejected, extra = [], [], []
    t0 = last_t = None
    now = 0.0
    missed = 0
    moved = False
    for t, detect in frames:
        if t0 is None:
            t0 = t
        now = t - t0
        predicted = start if f is None else f.position_at(t)
        p = detect(predicted if (f is not None and missed < WIDEN_AFTER) else None)
        sigma = info = None
        if p is not None and len(p) > 2:
            sigma, info = p[2], (p[3] if len(p) > 3 else None)
        accepted = False
        if p is not None and max_reach is not None and math.dist(p[:2], start) > max_reach:
            p = None                                     # further than this shot can roll: not the ball
        if p is not None and any(math.dist(p[:2], q) <= ignore_radius for q in ignore):
            p = None                                     # something still seen there before the shot
        if p is not None:
            if f is None:
                if math.hypot(p[0] - start[0], p[1] - start[1]) <= MAX_FIRST_DIST:
                    f = BallFilter(p[0], p[1], t, velocity_sigma=FIRST_VELOCITY_SIGMA,
                                   pos_sigma=sigma or POS_SIGMA)
                    accepted = True
            elif f.update(p[0], p[1], t, sigma=sigma):
                accepted = True
                rejected = []
            else:
                rejected.append((t, p[0], p[1]))
                if _consistent(rejected[-REACQUIRE:]):
                    (ta, xa, ya), (tb, xb, yb) = rejected[-2], rejected[-1]
                    f = BallFilter(xb, yb, tb, velocity=((xb - xa) / (tb - ta), (yb - ya) / (tb - ta)))
                    accepted = True
                    rejected = []
        if accepted:
            points.append((now, p[0], p[1]))
            if info is not None:
                extra.append(info)
            last_t = now
            missed = 0
            moved = moved or math.hypot(p[0] - start[0], p[1] - start[1]) > MOVE_DIST
        else:
            missed += 1
            if f is not None:
                f.predict(t)
        if follow is not None:
            follow(start if f is None else f.position)
        may_stop = moved or (not wait_for_motion and now >= MIN_TRACK_TIME)
        if may_stop and is_stopped(points, now):
            recent = [(x, y) for tt, x, y in points if tt >= now - STOP_TIME]
            rest = (sum(q[0] for q in recent) / len(recent), sum(q[1] for q in recent) / len(recent))
            return Track('stopped', points, points[-1][1:], (0.0, 0.0), rest, now, extra)
        if f is not None and moved and last_t is not None:
            seen = points[-1][1:]
            rest, t_stop = predicted_rest(seen, f.velocity, decel)
            if now - last_t > max(LOST_MIN_TIME, t_stop + LOST_MARGIN):
                return Track('lost', points, seen, f.velocity, clamp_reach(rest, start, max_reach), now, extra)
        if now > timeout:
            break
    velocity = f.velocity if f is not None else (0.0, 0.0)
    seen = points[-1][1:] if points else tuple(start)
    rest, _ = predicted_rest(seen, velocity, decel)
    return Track('timeout', points, seen, velocity, clamp_reach(rest, start, max_reach), now, extra)


def _consistent(dets, step=REACQUIRE_STEP):
    """True if there are REACQUIRE detections [(t, x, y)] each within step*dt-ish
    of the previous (they look like one moving ball)."""
    if len(dets) < REACQUIRE:
        return False
    return all(math.hypot(x1 - x0, y1 - y0) <= step * max(t1 - t0, 1e-3) + 2 * POS_SIGMA
               for (t0, x0, y0), (t1, x1, y1) in zip(dets, dets[1:]))


# --- With ROS ---

def aim_before_swing(node, ball, direction, frame, ahead=AIM_AHEAD):
    """Point the head ahead of the ball along the shot direction (rad in frame),
    so the camera sees the ball leave. Blocking: call it before the downswing."""
    target = (ball[0] + ahead * math.cos(direction), ball[1] + ahead * math.sin(direction),
              ball_detector.BALL_RADIUS)
    return head.look_at(node, target, frame)


def detection_sigma(head_speed, range_m):
    """Noise (m) of a detection made with the head turning at head_speed (rad/s)
    at range_m from the camera."""
    return POS_SIGMA + HEAD_MOTION_SIGMA * abs(head_speed) * range_m


def image_time(now_wall, now_ros_ns, stamp_ns, max_age=MAX_IMAGE_AGE):
    """Wall-clock time an image was taken: now minus its age by the ROS clock
    (now_ros_ns - stamp_ns), or now if the stamp is missing or odd."""
    age = (now_ros_ns - stamp_ns) / 1e9
    return now_wall - age if stamp_ns and 0.0 <= age <= max_age else now_wall


def _head_state(node):
    """(pan, tilt, pan speed, tilt speed) from /joint_states (nan if unknown)."""
    from mini_golf.manipulation import arm
    out = []
    for j in ('joint_head_pan', 'joint_head_tilt'):
        s = arm.joint_sample(node, j)
        out.append(s if s is not None else (0.0, float('nan'), float('nan')))
    (_, pan, vp), (_, tilt, vt) = out
    return pan, tilt, vp, vt


def camera_frames(node, timeout=TIMEOUT, poll=0.005):
    """(t, detect) for each new colour frame, until timeout; t is when the image
    was taken. detect() runs the ball detector on that frame, inside a window
    around the predicted position, and returns (x, y, sigma, head info)."""
    def make_detect(frame, exclude, times):
        def detect(roi_center):
            roi = None
            if roi_center is not None:
                uv = ball_detector.project(node, (roi_center[0], roi_center[1],
                                                  ball_detector.BALL_RADIUS), frame)
                if uv is not None:
                    roi = (uv[0] - ROI_HALF, uv[1] - ROI_HALF, uv[0] + ROI_HALF, uv[1] + ROI_HALF)
            d = ball_detector.detect_ball(node, frame=frame, roi=roi, exclude=exclude, quiet=True)
            if d is None:
                return None
            pan, tilt, vp, vt = _head_state(node)
            speed = math.hypot(vp, vt) if math.isfinite(vp) and math.isfinite(vt) else 0.0
            sigma = detection_sigma(speed, d.depth)
            return (d.x, d.y, sigma, (round(times[0], 3), pan, tilt, vp, vt, sigma))
        return detect

    def frames(frame, exclude):
        end = time.time() + timeout
        last = None
        times = [0.0]                                  # the current frame's t (for the head log)
        detect = make_detect(frame, exclude, times)
        t0 = None
        while time.time() < end:
            msg = node.latest_color
            if msg is not None and msg is not last and node.latest_depth is not None:
                last = msg
                stamp = msg.header.stamp
                t = image_time(time.time(), node.get_clock().now().nanoseconds,
                               stamp.sec * 1_000_000_000 + stamp.nanosec)
                t0 = t if t0 is None else t0
                times[0] = t - t0
                yield t, detect
            else:
                time.sleep(poll)
    return frames


def track_shot(node, start, frame, exclude=(), follow_head=True, decel=DECEL,
               timeout=TIMEOUT, wait_for_motion=False, max_reach=None, head_ready=None, ignore=()):
    """Follow the ball from start ((x, y) in frame, before it moved) until it stops
    or is lost. Needs ball_detector.setup(node). max_reach, ignore: see run_tracker.
    head_ready: a threading.Event; the head only follows once it is set (start
    this at impact, in a thread, and set it when the arm has stopped: the module
    docstring). Without it, don't call this while the arm is moving. Returns a
    Track."""
    log = node.get_logger()
    follow = None
    if follow_head:
        def follow(p):
            if head_ready is None or head_ready.is_set():
                head.follow(node, (p[0], p[1], ball_detector.BALL_RADIUS), frame)
    frames = camera_frames(node, timeout)(frame, exclude)
    track = run_tracker(frames, start, follow, decel, timeout, wait_for_motion, max_reach, ignore)
    log.info(f'track: {track.status} after {track.duration:.1f} s, {len(track.points)} sightings; '
             f'last seen ({track.last_seen[0]:.2f}, {track.last_seen[1]:.2f}), rest '
             f'({track.predicted_rest[0]:.2f}, {track.predicted_rest[1]:.2f}) in {frame}')
    return track


def speeds(points):
    """Speeds (m/s) between consecutive track points [(t, x, y), ...]."""
    return [math.hypot(x1 - x0, y1 - y0) / (t1 - t0)
            for (t0, x0, y0), (t1, x1, y1) in zip(points, points[1:]) if t1 > t0]
