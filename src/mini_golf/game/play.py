"""A whole hole (G5): strokes until the ball touches the pin.

    g = play_game(node, rec)          node is a running HelloNode; rec a GameRecord
    g.result                          'hit', 'stopped' (gave up, see g.reason), 'max strokes'
    g.strokes, g.help, g.reason

scripts/play.py runs it. Each stroke is game/stroke.play_stroke (G4): find the
ball (from the last stroke's hint after the first), find the pin, choose the
shot (G3), drive, line up, check, swing, track, judge. Between strokes:

  - hit: the hole is done;
  - miss / unsure: the next stroke starts from where the ball went (the track's
    hint; the search drives to a viewing spot or asks if it has to);
  - stuck: play_stroke has already asked the person to move the ball; the next
    stroke looks for it in view;
  - not found: ask the person to put the ball where the robot can see it, then
    look for it in view;
  - failed (the drive, the approach or the pre-swing check): try again from
    where the ball is; after MAX_FAILS in a row ask for help, and stop if it
    still fails;
  - on the real course, localization is checked before every stroke (N6); if
    it fails the person is asked to set the 2D Pose Estimate in RViz.

The decisions (next_step) are pure logic, unit tested. Every stroke is logged
in rec (output/games/<time>_game/), with everything play_stroke logs.
"""
import math
import time
from collections import namedtuple

from mini_golf.game import course

MAX_FAILS = 2               # failed strokes in a row before asking for help...
GIVE_UP_FAILS = 3           # ...and before giving up

GameResult = namedtuple('GameResult', 'result strokes help reason')
Step = namedtuple('Step', 'action hint message')
# action: 'done' (the hole is over), 'next' (play another stroke from hint),
# 'help' (ask the person with message, then another stroke looking in view),
# 'stop' (give up, message says why).


def next_step(result, hint, fails, ask):
    """What to do after a stroke whose StrokeResult.result is result (its hint
    for the next stroke: hint); fails: failed strokes in a row, this one
    included; ask: whether a person can be asked."""
    if result == 'hit':
        return Step('done', None, 'the ball touched the pin')
    if result in ('miss', 'unsure'):
        return Step('next', hint, '')
    if result == 'stuck':
        # play_stroke asked the person to move the ball already (if it could)
        return Step('next', None, '') if ask else Step('stop', None, 'the ball is stuck')
    if result == 'not found':
        if not ask:
            return Step('stop', None, 'the ball was not found')
        return Step('help', None, 'the ball was not found: put it where the robot can see it '
                                  '(and nothing else white near it), then press Enter')
    if result == 'failed':
        if fails >= GIVE_UP_FAILS:
            return Step('stop', None, f'{fails} failed strokes in a row')
        if fails >= MAX_FAILS:
            if not ask:
                return Step('stop', None, f'{fails} failed strokes in a row')
            return Step('help', None, f'{fails} strokes in a row failed: check the robot and the ball '
                                      '(move it somewhere open if it is awkward), then press Enter')
        return Step('next', hint, '')
    if result == 'lined up':                    # a dry run
        return Step('stop', None, 'dry run')
    return Step('stop', None, f'unknown stroke result {result!r}')


def _localized(node, log, ask, rec=None):
    """On the course: True if AMCL's pose is good (asking the person to fix it
    once if not). In the test room: True. Each check is a 'localization' event
    in rec."""
    if not course.USE_MAP:
        return True
    from mini_golf.game import help
    from mini_golf.navigation import localization
    for attempt in (1, 2):
        ok, report = localization.check(node, lambda: time.sleep(0.1))
        for line in report:
            log.info(f'localization: {line}')
        if rec is not None:
            rec.event('localization', ok=ok, attempt=attempt, report=report,
                      pose=_pose(node))
        if ok:
            return True
        if attempt == 1 and ask:
            help.ask_for_help(node, 'not localized: set "2D Pose Estimate" in RViz again, then press Enter')
    return False


def _pose(node):
    try:
        from mini_golf.navigation import goal
        return goal.world_pose(node, course.world_frame())
    except Exception:
        return None


def play_game(node, rec, target=None, given_ball=None, hint=None, ask=True, max_strokes=None,
              startup=False, one_stroke=False):
    """Play the hole. target: the pin ((x, y), world frame; default course.yaml);
    given_ball / hint: as play_stroke, for the first stroke; ask: ask a person
    for help when needed; max_strokes: stop after this many (None: no limit);
    startup: home, stow and hand over the club first (manipulation/startup.py:
    the claw opens, so the club must not be in it yet); one_stroke: stop after
    the first stroke. Returns a GameResult."""
    from mini_golf.game import help, stroke
    from mini_golf.manipulation import arm
    from mini_golf.manipulation import startup as startup_mod
    from mini_golf.navigation import goal
    from mini_golf.perception import ball_detector
    log = node.get_logger()
    goal.setup(node)
    frame = course.world_frame()
    ball_detector.FLOOR_FRAME = frame
    if not _localized(node, log, ask, rec):
        log.error('Not localized: set "2D Pose Estimate" in RViz, check with scripts/check_localization.py')
        rec.finish(result='not localized')
        return GameResult('stopped', 0, 0, 'not localized')
    if target is None:
        target = course.target_position(None if course.USE_MAP else goal.world_pose(node, frame))
    log.info(f'Game: the pin at ({target[0]:.2f}, {target[1]:.2f}) in {frame}')
    rec.event('game start', target=target, frame=frame, start_pose=goal.world_pose(node, frame))
    ball_detector.setup(node)
    if startup:
        startup_mod.run(node)
    else:
        arm.tuck(node)

    strokes = fails = 0
    result, reason = 'stopped', ''
    while True:
        if max_strokes is not None and strokes >= max_strokes:
            result, reason = 'max strokes', f'{strokes} strokes'
            break
        if strokes and not _localized(node, log, ask, rec):
            result, reason = 'stopped', 'not localized'
            break
        strokes += 1
        r = stroke.play_stroke(node, target, frame, rec, hint=hint,
                               given_ball=given_ball if strokes == 1 else None, ask=ask)
        fails = fails + 1 if r.result == 'failed' else 0
        step = next_step(r.result, r.hint, fails, ask)
        rec.event('after stroke', stroke_result=r.result, reason=r.reason, ball=r.ball,
                  next=step.action, message=step.message)
        far = '' if r.ball is None else f', {math.dist(r.ball, target):.2f} m from the pin'
        log.info(f'Game: stroke {strokes}: {r.result.upper()}{far}')
        if step.action == 'done':
            result, reason = 'hit', step.message
            break
        if step.action == 'stop':
            result, reason = 'stopped', step.message
            break
        if step.action == 'help':
            answer = help.ask_for_help(node, step.message + ' (or type s to stop)')   # recorded in rec
            if answer is None or answer == 's':
                result, reason = 'stopped', 'stopped by the person'
                break
            fails = 0
        hint = step.hint
        if one_stroke:
            result, reason = 'stopped', 'one stroke'
            break
    try:
        arm.tuck(node)
    except Exception as e:
        log.warn(f'game: tuck failed ({e})')
    log.info(f'Game over: {result.upper()} after {strokes} stroke(s) ({reason})')
    helps = len(rec.data.get('help', []))      # every request (help.ask_for_help records them)
    rec.finish(result=result, strokes=strokes, help=helps, reason=reason)
    return GameResult(result, strokes, helps, reason)
