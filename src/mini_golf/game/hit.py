"""Did the ball touch the pin? Judged from the track and a look afterwards (P5).
Pure logic (no ROS); scripts/run_hit_check.py and the game call check_hit().

    j = judge(track, target, shape, found_after=None)
    j.result          'hit', 'miss' or 'unsure'
    j.reason          why, for the log
    j.closest         closest the ball's path came to the pin's axis (m)

R1 (2026-12-03) showed the pin never moves when the robot's shots hit it, and
the detector never picked out a ball touching it. So neither "the pin moved"
nor "the ball is seen at the pin" can be relied on. Instead:

HIT if
  - the ball's path (smoothed, see below) passes within hit_distance of the
    pin's axis: the pin's radius at ball height + the ball's radius + HIT_MARGIN;
  - or it turns sharply (more than DEFLECT_ANGLE) within DEFLECT_RADIUS of the
    pin: it bounced off it;
  - or it was last seen within LOST_NEAR of the pin, heading towards it, and
    the look afterwards didn't find it anywhere: it is most likely touching the
    pin, where the detector doesn't pick it out;
  - or it was seen at rest touching the pin (if the detector ever does).
MISS if it was seen at rest (stopped, or found afterwards) more than
MISS_DISTANCE from the pin, and none of the above.
UNSURE otherwise: the caller asks the person (y/n).

R1's tracks jump 10-40 cm between frames while the ball rolls (P4), so the
path is smoothed first (a running median of SMOOTH points): one wild point
next to the pin mustn't make a hit, and a false hit is the worse mistake.

R4 (2026-12-07): a false hit from a 4-point track that jumped from next to the
pin to a piece of tape 0.9 m away in 0.27 s. The median didn't smooth the
track's first point (its window was only two points). Now every point's window
is SMOOTH points (shifted at the ends), a stretch faster than MAX_BALL_SPEED is
a jump (not part of the path), and "the path passed the pin" needs at least
MIN_PATH_POINTS points.
"""
import math
from collections import namedtuple

BALL_RADIUS = 0.021335
HIT_MARGIN = 0.01           # m added to the touching distance
SMOOTH = 3                  # points in the running median
DEFLECT_RADIUS = 0.15       # m from the pin's axis: a sharp turn this close is a bounce off it
DEFLECT_ANGLE = math.radians(35)
DEFLECT_MIN_STEP = 0.04     # m, the stretches either side of a turn must be this long
MAX_BALL_SPEED = 3.0        # m/s: a stretch of the path faster than this is a jump between
                            # two different things, not the ball rolling
SLIVER_RADIUS = 0.03        # m round a pin sliver (perception/decoys.py): not the ball
MIN_PATH_POINTS = 3         # points needed before the path alone can make a hit
LOST_NEAR = 0.15            # m from the pin's axis: vanished there = probably touching it
MISS_DISTANCE = 0.12        # m beyond the touching distance: seen at rest this far = a miss

Judgement = namedtuple('Judgement', 'result reason closest')


def hit_distance(shape, margin=HIT_MARGIN):
    """Ball centre to pin axis when they touch, plus margin (m)."""
    return shape.diameter_at_ball_height / 2 + BALL_RADIUS + margin


def smooth(points, n=SMOOTH):
    """Running median of n of the track's (t, x, y) points -> [(x, y)]. At the
    ends the window is shifted to stay n points long (so the first and last
    points are smoothed too)."""
    if len(points) < n:
        return [(x, y) for _, x, y in points]
    h = n // 2
    out = []
    for i in range(len(points)):
        lo = min(max(0, i - h), len(points) - n)
        win = points[lo:lo + n]
        xs = sorted(p[1] for p in win)
        ys = sorted(p[2] for p in win)
        out.append((xs[len(xs) // 2], ys[len(ys) // 2]))
    return out


def _segment_distance(a, b, p):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def closest_approach(path, target, times=None, max_speed=MAX_BALL_SPEED):
    """Smallest distance (m) from target to the polyline path [(x, y)]. With
    times (one per point, s), stretches faster than max_speed are jumps: only
    their end points count, not the line between them."""
    if not path:
        return math.inf
    if len(path) == 1:
        return math.dist(path[0], target)
    best = min(math.dist(p, target) for p in path)
    for i, (a, b) in enumerate(zip(path, path[1:])):
        if times is not None:
            dt = times[i + 1] - times[i]
            if dt <= 0 or math.dist(a, b) / dt > max_speed:
                continue
        best = min(best, _segment_distance(a, b, target))
    return best


def deflection_near(path, target, radius=DEFLECT_RADIUS, angle=DEFLECT_ANGLE,
                    min_step=DEFLECT_MIN_STEP):
    """The largest turn (rad) the path makes at a point within radius of target,
    comparing the direction over min_step before and after it; 0 if none."""
    best = 0.0
    for i, p in enumerate(path):
        if math.dist(p, target) > radius:
            continue
        before = next((q for q in reversed(path[:i]) if math.dist(q, p) >= min_step), None)
        after = next((q for q in path[i + 1:] if math.dist(q, p) >= min_step), None)
        if before is None or after is None:
            continue
        a1 = math.atan2(p[1] - before[1], p[0] - before[0])
        a2 = math.atan2(after[1] - p[1], after[0] - p[0])
        turn = abs(math.atan2(math.sin(a2 - a1), math.cos(a2 - a1)))
        best = max(best, turn)
    return best if best > angle else 0.0


def heading_towards(position, velocity, target, path=()):
    """True if a ball at position moving at velocity (or, if it's ~0, along the
    end of path) is going towards target."""
    vx, vy = velocity
    if math.hypot(vx, vy) < 0.05 and len(path) >= 2:
        vx, vy = path[-1][0] - path[-2][0], path[-1][1] - path[-2][1]
    if math.hypot(vx, vy) < 1e-6:
        return False
    return vx * (target[0] - position[0]) + vy * (target[1] - position[1]) > 0


def judge(track, target, shape, found_after=None, slivers=()):
    """Judgement for a tracker.Track of a shot at the pin standing at target
    ((x, y), same frame), the pin's shape (course.TARGET_SHAPE), and where the
    ball was found by a look after the track ended (found_after, or None).
    slivers: ball-like things seen by the pin before the shot: track points and
    a ball found on one of them don't count."""
    def on_sliver(p):
        return any(math.dist(p, s) <= SLIVER_RADIUS for s in slivers)
    if slivers:
        kept = [p for p in track.points if not on_sliver(p[1:])]
        if len(kept) != len(track.points) or on_sliver(track.predicted_rest):
            # the track ended on a sliver: what is known is the last real sighting
            last = kept[-1][1:] if kept else track.last_seen
            stopped = track.status == 'stopped' and not on_sliver(track.predicted_rest)
            track = track._replace(points=kept, last_seen=last,
                                   status='stopped' if stopped else 'lost',
                                   predicted_rest=track.predicted_rest if stopped else last,
                                   last_velocity=(0.0, 0.0) if not stopped else track.last_velocity)
        if found_after is not None and on_sliver(found_after):
            found_after = None
    touch = hit_distance(shape)
    path = smooth(track.points)
    closest = closest_approach(path, target, [p[0] for p in track.points])
    if closest <= touch and len(path) >= MIN_PATH_POINTS:
        return Judgement('hit', f'the path passed {closest * 100:.0f} cm from the pin', closest)
    turn = deflection_near(path, target)
    if turn:
        return Judgement('hit', f'it turned {math.degrees(turn):.0f} deg next to the pin', closest)

    rest = found_after if found_after is not None else (
        track.predicted_rest if track.status == 'stopped' else None)
    if rest is not None:
        d = math.dist(rest, target)
        closest = min(closest, d)
        if d <= touch:
            return Judgement('hit', f'seen at rest touching the pin ({d * 100:.0f} cm)', closest)
        if d > touch + MISS_DISTANCE:
            return Judgement('miss', f'seen at rest {d * 100:.0f} cm from the pin', closest)
        return Judgement('unsure', f'seen at rest {d * 100:.0f} cm from the pin (close)', closest)

    if track.points:
        last = track.last_seen
        d = math.dist(last, target)
        if d <= LOST_NEAR and heading_towards(last, track.last_velocity, target, path):
            return Judgement('hit', f'lost {d * 100:.0f} cm from the pin heading into it, and not '
                                    'found anywhere else', closest)
        return Judgement('unsure', f'lost {d * 100:.0f} cm from the pin and not found', closest)
    return Judgement('unsure', 'the ball was never seen moving', closest)


# --- With ROS ---

def look_after(node, track, target, frame, exclude=()):
    """After a track that didn't see the ball stop: search for it from the
    track's hint (perception/ball_search.find_ball_from_hint, P6) without
    driving or turning the base (the robot watches the pin), including the full
    head sweep, so "not found" means not found anywhere in view. Returns the
    ball's (x, y) in frame, or None."""
    from mini_golf.perception import ball_search
    r = ball_search.find_ball_from_hint(node, ball_search.hint_from_track(track), frame, exclude,
                                        drive=False, sweep=True, ask=False, base_turns=0)
    if r.ball is not None:
        node.get_logger().info(f'hit check: ball found at ({r.ball[0]:.2f}, {r.ball[1]:.2f}) in '
                               f'{frame} ({r.how})')
    else:
        node.get_logger().info('hit check: ball not found after the track')
    return r.ball


def check_hit(node, track, target, shape, frame, exclude=(), ask=True, slivers=()):
    """judge() a shot, looking for the ball first if the track didn't see it stop.
    On 'unsure' (and ask), the person decides (game/help.py, y/n). Returns the
    Judgement; a person's answer has reason 'the person said ...'."""
    found = None if track.status == 'stopped' else look_after(node, track, target, frame, exclude)
    j = judge(track, target, shape, found, slivers)
    node.get_logger().info(f'hit check: {j.result.upper()}: {j.reason}')
    if j.result == 'unsure' and ask:
        from mini_golf.game import help
        answer = help.prompt(node, f'Did the ball touch the pin? ({j.reason}) Type y or n',
                             choices=['y', 'n'])
        if answer in ('y', 'n'):
            j = Judgement('hit' if answer == 'y' else 'miss', f'the person said {answer} ({j.reason})',
                          j.closest)
    return j
