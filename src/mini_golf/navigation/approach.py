"""The precise approach (N4): after the rough drive (N2), line the club head up
with the ball using the head camera and small position-mode moves.

    c = plan_correction(ball_base, yaw_error, extension, club_model)   pure: the next move
    r = align(node, shot_yaw, frame, ball_hint)                         drive it -> AlignResult

Nav2 stops within 0.15 m and 0.25 rad; the pin needs about +-1 deg and a couple
of cm. The robot's body hides the club's impact spot from the head camera (R1),
so the robot lines up with the ball PRE_IMPACT_AHEAD (0.2 m) in front (+x) of
the club head, where the camera sees it, and then drives that far straight
forward on odometry ("the blind move"). Moves, one at a time, re-measuring the
ball (base_link, median of a few frames) after each:
  1. turn in place until the heading (odometry yaw) is the shot heading;
  2. choose the arm extension that puts the club head level with the ball out
     to the side; if that needs an extension outside SWING_EXTENSION_RANGE,
     sidestep instead (turn 90 deg, drive, turn back). The arm itself is NOT
     moved: it stays tucked while the robot looks (R3: an arm extended to ~0.3 m
     sat between the camera and the ball and hid it at the last looks). The
     swing (and run_approach.py --show) extends it to AlignResult.extension
     when it lowers the club;
  3. drive straight forward or back until the ball is PRE_IMPACT_AHEAD in front
     of the club head;
until all three are within tolerance, then the blind move. The base never gets
closer to the ball than MIN_BASE_TO_BALL anywhere along a move (the ball is
~0.75 m out to the side, so it never comes close; a correction that would is
refused).

After R2 (3.7, 2026-12-05), where the corrections chased something white that
wasn't the ball (the robot drove back and forth, and once over the ball):
  - every look ignores the pin (exclude) and takes only a ball near where it
    should be: within FIRST_LOOK_RADIUS of the hint at the first look, then
    within MAX_JUMP of where the last look and the moves since put it. Anything
    else ends the approach ("the ball isn't where it should be") instead of
    being chased;
  - the moves together may not take the base more than MAX_TRAVEL from where the
    approach started;
  - every look and move is kept (AlignResult.steps) for the game log.

After R3 (2026-12-07): the last translate brings the ball in under the tucked
arm, and the robot-body mask (rightly) hides it, so the next look saw nothing
and the approach stopped. Now a look that finds no ball, where the ball should
be inside the body mask (ball_detector.hidden_by_body), carries on with the
ball predicted from the last look that saw it and odometry since then
(predict_ball): the corrections and the blind move then use that. Only while the
base has moved at most MAX_HIDDEN_TRAVEL since the ball was last seen; a ball
missing where the camera would see it still ends the approach.

And (R3, the same day): a look that finds nothing near where the ball should
be, but sees one ball-like thing elsewhere in the picture (_elsewhere), trusts
the camera: it takes that as the ball and goes on from there (it is logged, and
the next looks expect it there). Only with several ball-like things in view, or
none (and the ball not hidden by the body), does the look end the approach.

Base moves are the driver's relative translate_mobile_base / rotate_mobile_base
in position mode (move_to_pose), not cmd_vel: no controller to tune, and
odometry is good over these short moves. The arm is out to the side but tucked
(club high and inside) while the base makes these small, slow moves; N5 checks
before the swing.
"""
import math
import time
from collections import namedtuple

from mini_golf.game.shot import PRE_IMPACT_AHEAD
from mini_golf.ros_utils import floor_pose

YAW_TOL = math.radians(0.5)         # rad
ALONG_TOL = 0.01                    # m, ball to PRE_IMPACT_AHEAD in front of the club head
SIDE_TOL = 0.01                     # m, ball to club head out to the side
SWING_EXTENSION_RANGE = (0.10, 0.45)    # m: the extensions the swing may use. Below ~0.1 the
                                    # club's arc comes round close to the base (not measured:
                                    # check in R2); 0.45 of the arm's 0.52 leaves a margin
MIN_BASE_TO_BALL = 0.45             # m, base_link to the ball's centre
MAX_ROTATE = math.radians(30)       # rad per move (bigger errors take several)
MAX_TRANSLATE = 0.3                 # m per move
MAX_ITERATIONS = 12
FIRST_LOOK_RADIUS = 0.40            # m: the first look takes a ball this close to the hint
                                    # (the ball was measured before the drive; Nav2 stops
                                    # within 0.15 m and 14 deg)
MAX_JUMP = 0.15                     # m: later looks take a ball this close to where it should be
MAX_TRAVEL = 0.80                   # m: the moves may not take the base further than this
                                    # from where the approach started (the pre-impact pose
                                    # is ~0.3 m ahead of staging, plus Nav2's error)
MAX_HIDDEN_TRAVEL = 0.40            # m: how far the base may move on odometry alone while
                                    # the ball is hidden by the robot's body (one translate
                                    # is at most MAX_TRANSLATE)
MEASURE_FRAMES = 5
SETTLE = 0.5                        # s after a move before measuring

Correction = namedtuple('Correction', 'kind value reason')
# kind: 'rotate' (rad, + = left), 'extend' (the arm extension to set, m),
# 'sidestep' (m, + = to the robot's left), 'translate' (m, + = forward),
# 'done' (value None), or 'fail' (value None, reason says why).

AlignResult = namedtuple('AlignResult', 'ok reason ball extension yaw_error along side '
                                        'iterations blind_commanded blind_moved steps',
                         defaults=((),))
# ball: the last camera measurement (base_link) before the blind move (or, if the
# robot's body hid the ball at the last looks, where odometry puts it); along,
# side: its errors then (m); yaw_error: rad; blind_commanded / blind_moved: the
# blind move asked and as measured by odometry (m, along the heading; None if not made).
# steps: per look, a dict: the robot's odometry pose, the ball seen (base_link) or
# None, the heading error, the extension, and the correction chosen; a look where
# the body hid the ball also has hidden=True, predicted (base_link) and
# travel_since_seen (m).


def errors(ball_base, extension, club_model, ahead=PRE_IMPACT_AHEAD):
    """(along, side) errors (m) of the ball from where it should be: ahead m in
    front of the club head at this extension. + along = the ball is too far
    forward; + side = it is to the left of the club head."""
    hx, hy = club_model.head(extension)
    return ball_base[0] - (hx + ahead), ball_base[1] - hy


def extension_for(club_model, y):
    """The extension that puts the club head at base_link y (not clamped)."""
    return (y - club_model.ay) / club_model.by


def path_clearance(ball_base, move):
    """Closest the ball (base_link) comes to the base's centre while the base
    moves straight from (0, 0) to move ((x, y), base_link)."""
    bx, by = ball_base
    mx, my = move
    L2 = mx * mx + my * my
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, (bx * mx + by * my) / L2))
    return math.hypot(bx - t * mx, by - t * my)


def plan_correction(ball_base, yaw_error, extension, club_model, ahead=PRE_IMPACT_AHEAD,
                    ext_range=SWING_EXTENSION_RANGE, yaw_tol=YAW_TOL, along_tol=ALONG_TOL,
                    side_tol=SIDE_TOL, min_base_to_ball=MIN_BASE_TO_BALL):
    """The next Correction for the ball at ball_base ((x, y) in base_link),
    yaw_error (rad: the shot heading minus the robot's, + = turn left) and the
    arm extension now (m)."""
    bx, by = ball_base
    if math.hypot(bx, by) < min_base_to_ball:
        return Correction('fail', None, f'the ball is {math.hypot(bx, by):.2f} m from the base')
    if abs(yaw_error) > yaw_tol:
        turn = max(-MAX_ROTATE, min(MAX_ROTATE, yaw_error))
        # turning about the base keeps the ball's distance: always safe
        return Correction('rotate', turn, f'heading {math.degrees(yaw_error):+.1f} deg off')
    along, side = errors(ball_base, extension, club_model, ahead)
    if abs(side) > side_tol:
        e = extension_for(club_model, by)
        if ext_range[0] <= e <= ext_range[1]:
            return Correction('extend', e, f'club head {side * 100:+.1f} cm from the ball out to the side')
        # out of the arm's range: move the base sideways so the ball is at the
        # middle of the range
        mid = sum(ext_range) / 2
        step = by - club_model.head(mid)[1]          # + = the robot moves left
        if path_clearance(ball_base, (0.0, step)) < min_base_to_ball:
            return Correction('fail', None, 'a sidestep would bring the base too close to the ball')
        return Correction('sidestep', step, f'the ball is out of the arm\'s reach ({e:.2f} m '
                                            f'extension needed)')
    if abs(along) > along_tol:
        d = max(-MAX_TRANSLATE, min(MAX_TRANSLATE, along))
        if path_clearance(ball_base, (d, 0.0)) < min_base_to_ball:
            return Correction('fail', None, 'driving there would bring the base too close to the ball')
        return Correction('translate', d, f'ball {along * 100:+.1f} cm from {ahead * 100:.0f} cm in '
                                          'front of the club head')
    return Correction('done', None, 'within tolerance')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def predict_ball(ball_base, pose_then, pose_now):
    """Where a still ball seen at ball_base (base_link) from the odometry pose
    pose_then ((x, y, yaw)) is in base_link from pose_now."""
    c, s = math.cos(pose_then[2]), math.sin(pose_then[2])
    wx = pose_then[0] + c * ball_base[0] - s * ball_base[1]
    wy = pose_then[1] + s * ball_base[0] + c * ball_base[1]
    c, s = math.cos(pose_now[2]), math.sin(pose_now[2])
    dx, dy = wx - pose_now[0], wy - pose_now[1]
    return (c * dx + s * dy, -s * dx + c * dy)


# --- With ROS ---

def _odom(node):
    x, y, a = floor_pose(node)[0]
    return float(x), float(y), float(a)


def _base_move(node, kind, value):
    node.move_to_pose({kind: float(value)}, blocking=True)
    time.sleep(SETTLE)


def _measure(node, hint_base, radius, exclude=()):
    """The ball (x, y) in base_link within radius of hint_base (looking there
    first; the pin's pixels and anything further away ignored), or None."""
    from mini_golf.perception import ball_detector, head
    from mini_golf.perception.ball_detector import BALL_RADIUS
    head.look_at(node, (hint_base[0], hint_base[1], BALL_RADIUS), 'base_link')
    m = ball_detector.measure_ball(node, frame='base_link', n=MEASURE_FRAMES, exclude=exclude,
                                   near=hint_base, near_radius=radius)
    return None if m is None else (m.x, m.y)


def _elsewhere(node, exclude):
    """(the one ball-like thing in view, (x, y) in base_link, or None; every
    candidate place) for a look that found nothing where the ball should be."""
    from mini_golf.perception import ball_detector
    try:
        return ball_detector.sole_ball(node, 'base_link', n=MEASURE_FRAMES, exclude=exclude)
    except Exception as e:
        node.get_logger().warn(f'approach: could not look for the ball elsewhere: {e}')
        return None, []


def _hidden(node, point_base):
    """True if a ball at point_base (base_link) is behind the robot-body mask now."""
    from mini_golf.perception import ball_detector
    try:
        return ball_detector.hidden_by_body(node, point_base, 'base_link')
    except Exception as e:
        node.get_logger().warn(f'approach: could not check the robot-body mask: {e}')
        return False


def _candidates(node, exclude):
    """Every ball-like thing in the latest frame, (x, y) in base_link (for logs)."""
    from mini_golf.perception import ball_detector
    try:
        return [(d.x, d.y) for d in ball_detector.detect_balls(node, 'base_link', exclude=exclude, quiet=True)]
    except Exception:
        return []


def _head(node):
    """(pan, tilt) from /joint_states, or None (for logs)."""
    js = getattr(node, 'joint_state', None)
    if js is None:
        return None
    j = dict(zip(js.name, js.position))
    return (j.get('joint_head_pan'), j.get('joint_head_tilt'))


def _exclusions_in_base(node, exclude, frame):
    """The exclusions (in frame) moved into base_link, for looks in base_link."""
    if not exclude:
        return []
    from mini_golf.navigation import goal
    pose = goal.world_pose(node, frame)
    if pose is None:
        return []
    c, s = math.cos(pose[2]), math.sin(pose[2])
    out = []
    for e in exclude:
        dx, dy = e.x - pose[0], e.y - pose[1]
        out.append(e._replace(x=c * dx + s * dy, y=-s * dx + c * dy))
    return out


def align(node, shot_yaw, frame, ball_hint, club_model=None, ahead=PRE_IMPACT_AHEAD, blind=True,
          exclude=(), on_look=None):
    """Line up for a shot from about the staging pose. shot_yaw: the robot's
    heading for the shot (rad, in frame: shot.shot_pose's yaw); ball_hint: the
    ball's (x, y) in frame (measured before the drive); exclude: Exclusions in
    frame (the pin: ball_detector.pin_exclusion). With blind, finish with the
    blind move forward. on_look(step, exclusions): called after every look (and
    its correction), for logs: step holds the look's data, including every
    ball-like candidate in view ('candidates', base_link); exclusions are the
    pin's, in base_link. Needs ball_detector.setup(node). Returns an AlignResult."""
    from mini_golf.manipulation import arm, club
    from mini_golf.navigation import goal
    log = node.get_logger()
    club_model = club.CLUB if club_model is None else club_model
    node.switch_to_position_mode()
    if not arm.is_tucked(node):
        # Stowed counts as safe to drive, but the extension is only changed with the
        # club tucked (high, over the basket): a stowed arm is low over it.
        log.info('approach: tucking the club first')
        arm.tuck(node)
    steps = []
    joints = arm.joint_positions(node) or {}
    extension = joints.get('wrist_extension', arm.TUCK_EXTENSION)   # chosen, not moved to

    def result(ok, reason, ball=None, extension=None, yaw_error=None, along=None, side=None,
               iterations=0, commanded=None, moved=None):
        return AlignResult(ok, reason, ball, extension, yaw_error, along, side, iterations,
                           commanded, moved, tuple(steps))

    # The shot heading in odom: odometry doesn't jump during these moves (AMCL may).
    world = goal.world_pose(node, frame)
    if world is None:
        return result(False, f'no robot pose in {frame}')
    start = _odom(node)
    odom_target = wrap(start[2] + wrap(shot_yaw - world[2]))
    c, s = math.cos(world[2]), math.sin(world[2])
    dx, dy = ball_hint[0] - world[0], ball_hint[1] - world[1]
    hint = (c * dx + s * dy, -s * dx + c * dy)                # in base_link
    radius = FIRST_LOOK_RADIUS
    last = None
    seen = None                 # (ball in base_link, odometry pose) at the last look that saw it
    for i in range(1, MAX_ITERATIONS + 1):
        base_excl = _exclusions_in_base(node, exclude, frame)
        ball = _measure(node, hint, radius, base_excl)
        pose = _odom(node)
        step = {'look': i, 'time': time.time(), 'odom': pose, 'expected': hint, 'radius': radius,
                'ball': ball, 'candidates': _candidates(node, base_excl), 'head': _head(node)}
        if ball is None:
            # Not where it should be: if the camera sees the one ball-like thing
            # somewhere else, trust the camera.
            sole, places = _elsewhere(node, base_excl)
            step['elsewhere'] = [list(p) for p in places]
            if sole is not None:
                off = math.dist(sole, hint)
                ball = sole
                step.update(ball=sole, seen_elsewhere=True, off_expected=off)
                log.warn(f'approach {i}: the ball is at ({sole[0]:.3f}, {sole[1]:.3f}) in base_link, '
                         f'{off * 100:.0f} cm from where it should be; using what the camera sees')
        if ball is not None:
            seen = (ball, pose)
        elif seen is not None:
            # Not seen: if it should be behind the robot's own body (the tucked arm),
            # go on with where odometry puts it since it was last seen.
            predicted = predict_ball(seen[0], seen[1], pose)
            travel = math.hypot(pose[0] - seen[1][0], pose[1] - seen[1][1])
            if _hidden(node, predicted):
                if travel <= MAX_HIDDEN_TRAVEL:
                    ball = predicted
                    step.update(hidden=True, predicted=predicted, travel_since_seen=travel)
                    log.info(f'approach {i}: the ball is hidden by the robot\'s body; using where '
                             f'odometry puts it, ({predicted[0]:.3f}, {predicted[1]:.3f}) in base_link '
                             f'({travel * 100:.1f} cm moved since it was last seen)')
                else:
                    step.update(hidden=True, predicted=predicted, travel_since_seen=travel)
                    steps.append(step)
                    if on_look is not None:
                        on_look(step, base_excl)
                    why = (f'the ball is hidden by the robot\'s body and the base has moved '
                           f'{travel * 100:.0f} cm since it was last seen (at most '
                           f'{MAX_HIDDEN_TRAVEL * 100:.0f} cm on odometry alone)')
                    log.error(f'approach {i}: {why}')
                    return result(False, why, last, iterations=i)
        if ball is None:
            steps.append(step)
            if on_look is not None:
                on_look(step, base_excl)
            why = (f'no ball within {radius * 100:.0f} cm of where it should be '
                   f'({hint[0]:.2f}, {hint[1]:.2f} in base_link)')
            if len(step['elsewhere']) > 1:
                why += (', and ' + str(len(step['elsewhere'])) + ' ball-like things elsewhere: ' +
                        ', '.join(f'({p[0]:.2f}, {p[1]:.2f})' for p in step['elsewhere']))
            log.error(f'approach {i}: {why}')
            return result(False, f'the ball isn\'t where it should be: {why}', last, iterations=i)
        last, hint, radius = ball, ball, MAX_JUMP
        yaw_error = wrap(odom_target - pose[2])
        corr = plan_correction(ball, yaw_error, extension, club_model, ahead)
        step.update(yaw_error=yaw_error, extension=extension, correction=corr.kind, value=corr.value,
                    reason=corr.reason)
        log.info(f'approach {i}: ball ({ball[0]:.3f}, {ball[1]:.3f}) in base_link, heading '
                 f'{math.degrees(yaw_error):+.1f} deg off, extension {extension:.3f}: '
                 f'{corr.kind} {"" if corr.value is None else f"{corr.value:+.3f}"} ({corr.reason})')
        # how far the base would end up from where the approach started
        move = {'translate': (corr.value, 0.0), 'sidestep': (0.0, corr.value)}.get(corr.kind)
        if move is not None:
            ca, sa = math.cos(pose[2]), math.sin(pose[2])
            nx = pose[0] + ca * move[0] - sa * move[1]
            ny = pose[1] + sa * move[0] + ca * move[1]
            if math.hypot(nx - start[0], ny - start[1]) > MAX_TRAVEL:
                corr = Correction('fail', None, f'that would take the base more than '
                                                f'{MAX_TRAVEL:.1f} m from where the approach started')
                step.update(correction='fail', value=None, reason=corr.reason)
                log.error(f'approach {i}: {corr.reason}')
        steps.append(step)
        if on_look is not None:
            on_look(step, base_excl)
        if corr.kind == 'fail':
            return result(False, corr.reason, ball, extension, yaw_error, iterations=i)
        if corr.kind == 'done':
            along, side = errors(ball, extension, club_model, ahead)
            commanded = moved = None
            if blind:
                before = _odom(node)
                commanded = ahead
                _base_move(node, 'translate_mobile_base', ahead)
                after = _odom(node)
                moved = ((after[0] - before[0]) * math.cos(before[2]) +
                         (after[1] - before[1]) * math.sin(before[2]))
                log.info(f'approach: blind move {commanded * 100:.1f} cm forward, odometry says '
                         f'{moved * 100:.1f} cm')
            return result(True, 'lined up', ball, extension, yaw_error, along, side, i, commanded, moved)
        if corr.kind == 'rotate':
            _base_move(node, 'rotate_mobile_base', corr.value)
            a = -corr.value
            hint = (math.cos(a) * ball[0] - math.sin(a) * ball[1], math.sin(a) * ball[0] + math.cos(a) * ball[1])
        elif corr.kind == 'translate':
            _base_move(node, 'translate_mobile_base', corr.value)
            hint = (ball[0] - corr.value, ball[1])
        elif corr.kind == 'extend':
            extension = corr.value              # for the swing; the arm stays tucked (see above)
        elif corr.kind == 'sidestep':
            _base_move(node, 'rotate_mobile_base', math.pi / 2)
            _base_move(node, 'translate_mobile_base', corr.value)
            _base_move(node, 'rotate_mobile_base', -math.pi / 2)
            hint = (ball[0], ball[1] - corr.value)
    return result(False, f'not lined up after {MAX_ITERATIONS} moves', last, iterations=MAX_ITERATIONS)
