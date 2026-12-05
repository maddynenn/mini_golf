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
  2. set the arm extension so the club head is level with the ball out to the
     side (the club stays tucked: high and inside); if that needs an extension
     outside SWING_EXTENSION_RANGE, sidestep instead (turn 90 deg, drive, turn back);
  3. drive straight forward or back until the ball is PRE_IMPACT_AHEAD in front
     of the club head;
until all three are within tolerance, then the blind move. The base never gets
closer to the ball than MIN_BASE_TO_BALL (the ball is ~0.75 m out to the side,
so it never comes close; a correction that would is refused).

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
MEASURE_FRAMES = 5
SETTLE = 0.5                        # s after a move before measuring

Correction = namedtuple('Correction', 'kind value reason')
# kind: 'rotate' (rad, + = left), 'extend' (the arm extension to set, m),
# 'sidestep' (m, + = to the robot's left), 'translate' (m, + = forward),
# 'done' (value None), or 'fail' (value None, reason says why).

AlignResult = namedtuple('AlignResult', 'ok reason ball extension yaw_error along side '
                                        'iterations blind_commanded blind_moved')
# ball: the last camera measurement (base_link) before the blind move; along,
# side: its errors then (m); yaw_error: rad; blind_commanded / blind_moved: the
# blind move asked and as measured by odometry (m, along the heading; None if not made).


def errors(ball_base, extension, club_model, ahead=PRE_IMPACT_AHEAD):
    """(along, side) errors (m) of the ball from where it should be: ahead m in
    front of the club head at this extension. + along = the ball is too far
    forward; + side = it is to the left of the club head."""
    hx, hy = club_model.head(extension)
    return ball_base[0] - (hx + ahead), ball_base[1] - hy


def extension_for(club_model, y):
    """The extension that puts the club head at base_link y (not clamped)."""
    return (y - club_model.ay) / club_model.by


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
        if abs(by - step) < min_base_to_ball:
            return Correction('fail', None, 'a sidestep would bring the base too close to the ball')
        return Correction('sidestep', step, f'the ball is out of the arm\'s reach ({e:.2f} m '
                                            f'extension needed)')
    if abs(along) > along_tol:
        d = max(-MAX_TRANSLATE, min(MAX_TRANSLATE, along))
        return Correction('translate', d, f'ball {along * 100:+.1f} cm from {ahead * 100:.0f} cm in '
                                          'front of the club head')
    return Correction('done', None, 'within tolerance')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# --- With ROS ---

def _odom(node):
    x, y, a = node.get_robot_floor_pose_xya()[0]
    return float(x), float(y), float(a)


def _base_move(node, kind, value):
    node.move_to_pose({kind: float(value)}, blocking=True)
    time.sleep(SETTLE)


def _measure(node, hint_base):
    """The ball (x, y) in base_link, looking at hint_base first; None if not seen."""
    from mini_golf.perception import ball_detector, head
    from mini_golf.perception.ball_detector import BALL_RADIUS
    head.look_at(node, (hint_base[0], hint_base[1], BALL_RADIUS), 'base_link')
    m = ball_detector.measure_ball(node, frame='base_link', n=MEASURE_FRAMES)
    return None if m is None else (m.x, m.y)


def align(node, shot_yaw, frame, ball_hint, club_model=None, ahead=PRE_IMPACT_AHEAD, blind=True):
    """Line up for a shot from about the staging pose. shot_yaw: the robot's
    heading for the shot (rad, in frame: shot.shot_pose's yaw); ball_hint: the
    ball's (x, y) in frame. With blind, finish with the blind move forward.
    Needs ball_detector.setup(node). Returns an AlignResult."""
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
    # The shot heading in odom: odometry doesn't jump during these moves (AMCL may).
    world = goal.world_pose(node, frame)
    if world is None:
        return AlignResult(False, f'no robot pose in {frame}', None, None, None, None, None, 0, None, None)
    odom_target = wrap(_odom(node)[2] + wrap(shot_yaw - world[2]))
    c, s = math.cos(world[2]), math.sin(world[2])
    dx, dy = ball_hint[0] - world[0], ball_hint[1] - world[1]
    hint = (c * dx + s * dy, -s * dx + c * dy)                # in base_link
    ball, last = None, None
    for i in range(1, MAX_ITERATIONS + 1):
        ball = _measure(node, hint)
        if ball is None:
            return AlignResult(False, 'ball not seen', last, None, None, None, None, i, None, None)
        last, hint = ball, ball
        joints = arm.joint_positions(node) or {}
        extension = joints.get('wrist_extension', 0.2)
        yaw_error = wrap(odom_target - _odom(node)[2])
        corr = plan_correction(ball, yaw_error, extension, club_model, ahead)
        log.info(f'approach {i}: ball ({ball[0]:.3f}, {ball[1]:.3f}) in base_link, heading '
                 f'{math.degrees(yaw_error):+.1f} deg off, extension {extension:.3f}: '
                 f'{corr.kind} {"" if corr.value is None else f"{corr.value:+.3f}"} ({corr.reason})')
        if corr.kind == 'fail':
            return AlignResult(False, corr.reason, ball, extension, yaw_error, None, None, i, None, None)
        if corr.kind == 'done':
            along, side = errors(ball, extension, club_model, ahead)
            commanded = moved = None
            if blind:
                start = _odom(node)
                commanded = ahead
                _base_move(node, 'translate_mobile_base', ahead)
                end = _odom(node)
                moved = (end[0] - start[0]) * math.cos(start[2]) + (end[1] - start[1]) * math.sin(start[2])
                log.info(f'approach: blind move {commanded * 100:.1f} cm forward, odometry says '
                         f'{moved * 100:.1f} cm')
            return AlignResult(True, 'lined up', ball, extension, yaw_error, along, side, i,
                               commanded, moved)
        if corr.kind == 'rotate':
            _base_move(node, 'rotate_mobile_base', corr.value)
            a = -corr.value
            hint = (math.cos(a) * ball[0] - math.sin(a) * ball[1], math.sin(a) * ball[0] + math.cos(a) * ball[1])
        elif corr.kind == 'translate':
            _base_move(node, 'translate_mobile_base', corr.value)
            hint = (ball[0] - corr.value, ball[1])
        elif corr.kind == 'extend':
            arm.move(node, {'wrist_extension': corr.value})
        elif corr.kind == 'sidestep':
            _base_move(node, 'rotate_mobile_base', math.pi / 2)
            _base_move(node, 'translate_mobile_base', corr.value)
            _base_move(node, 'rotate_mobile_base', -math.pi / 2)
            hint = (ball[0], ball[1] - corr.value)
    return AlignResult(False, f'not lined up after {MAX_ITERATIONS} moves', last, None, None, None,
                       None, MAX_ITERATIONS, None, None)
