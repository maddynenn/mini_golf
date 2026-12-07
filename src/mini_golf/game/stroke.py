"""One stroke, end to end (G4): find the ball and the pin, choose the shot, drive
and line up, check, swing, follow the ball, and judge whether it touched the pin.

    r = play_stroke(node, target, frame, rec, hint=None)
    r.result            'hit', 'miss', 'unsure' (the person wasn't asked), 'stuck',
                        'not found', 'no shot' or 'failed'
    r.ball              where the ball is now (or should be), for the next stroke
    r.hint              a ball_search.Hint for finding it next time
    r.reason

The steps (each one logged in rec, a game/record.GameRecord, with pictures):
  1. the pin, found near the target with the camera and lidar
     (target_detector.measure_target); its white pixels are ignored from then on;
  2. the ball: from the last stroke's hint (ball_search.find_ball_from_hint: it
     looks there, drives to a viewing spot if it's hidden, sweeps, asks), or,
     on the first stroke, whatever single ball-like thing is in view (it stops
     if there are several: nothing can tell which is the ball);
  3. the shot: game/shot_planner.plan_shot on the lidar's obstacle map: the
     best few (direction, speed) with their stances; none = the ball is stuck:
     ask for help;
  4. the drive to the staging pose (game/shot.drive_to_staging) for the best
     shot, or the next ones if the drive fails;
  5. the precise approach (navigation/approach.align), the 20 cm blind move;
  6. the swing at the chosen speed and the extension the approach chose, with
     the pre-swing check (game/preswing) plugged in; the head is aimed along the
     shot before the downswing and the ball is tracked (perception/tracker)
     while the club stays down;
  7. the judgement (game/hit.check_hit: from the track, and a look for the ball
     if the track lost it; the person is asked when it's unsure, if ask).
The club is tucked at the end, whatever happened.
"""
import math
from collections import namedtuple

from mini_golf.game import course, preswing, shot, shot_planner
from mini_golf.game.shot_model import MODEL

StrokeResult = namedtuple('StrokeResult', 'result ball hint reason')
REPLAN_SHIFT = 0.25         # m: if the close look moves the ball more than this, re-plan the shot
AT_PIN_P_HIT = 0.2          # a shot with at least this P(hit) is a shot at the pin (re-aimed at it)


def reaim(ball_far, ball_close, pin, direction, speed, p_hit, model=None):
    """(direction, speed) of a planned shot corrected for the ball being at
    ball_close rather than ball_far (R3: the first, far look was ~12 cm off).
    A shot at the pin (p_hit >= AT_PIN_P_HIT) keeps its small planned offset
    from the line to the pin, now from the true ball, and its speed is changed
    for the change in distance; a lay-up aims at the same landing point."""
    model = MODEL if model is None else model
    if p_hit >= AT_PIN_P_HIT:
        old_line = math.atan2(pin[1] - ball_far[1], pin[0] - ball_far[0])
        new_line = math.atan2(pin[1] - ball_close[1], pin[0] - ball_close[0])
        d = math.dist(ball_close, pin) - math.dist(ball_far, pin)
        new_speed = model.speed_for_distance(model.distance(speed) + d) if abs(d) > 0.05 else speed
        return direction + (new_line - old_line), new_speed
    roll = model.distance(speed)
    aim = (ball_far[0] + roll * math.cos(direction), ball_far[1] + roll * math.sin(direction))
    new_roll = math.dist(ball_close, aim)
    new_speed = model.speed_for_distance(new_roll) if abs(new_roll - roll) > 0.05 else speed
    return math.atan2(aim[1] - ball_close[1], aim[0] - ball_close[0]), new_speed
VERIFY_RADIUS = 0.40        # m: a ball hint given by a person must be this close to a ball seen


# --- finding the pin and the ball (also used by scripts/run_approach.py) ---

def locate_pin(node, target, frame):
    """((x, y) of the pin in frame, the TargetEstimate), measured near the target
    with the camera and lidar; the target itself if neither sees it."""
    from mini_golf.perception import head, target_detector
    head.look_at(node, (target[0], target[1], 0.15), frame)
    est = target_detector.measure_target(node, target, course.TARGET_SHAPE, frame, n=3)
    node.get_logger().info(f'Pin at ({est.x:.2f}, {est.y:.2f}) in {frame} (from {est.source})')
    return (est.x, est.y), est


def find_ball_in_view(node, frame, hint, exclude):
    """(ball (x, y) or None, why not, the candidates seen [(x, y, count)]). With
    hint (a rough position a person gave), the ball nearest it within
    VERIFY_RADIUS; without, the one ball-like thing in view (searching if there
    is none; refusing if there are several)."""
    from mini_golf.perception import ball_detector, ball_search, head
    log = node.get_logger()
    if hint is not None:
        head.look_at(node, (hint[0], hint[1], ball_detector.BALL_RADIUS), frame)
        cands = ball_detector.ball_candidates(node, frame, n=5, exclude=exclude)
        near = [c for c in cands if math.hypot(c[0] - hint[0], c[1] - hint[1]) <= VERIFY_RADIUS]
        if not near:
            seen = ', '.join(f'({c[0]:.2f}, {c[1]:.2f})' for c in cands) or 'nothing'
            return None, (f'no ball within {VERIFY_RADIUS * 100:.0f} cm of ({hint[0]:.2f}, '
                          f'{hint[1]:.2f}); seen: {seen}'), cands
        c = min(near, key=lambda c: math.hypot(c[0] - hint[0], c[1] - hint[1]))
        log.info(f'Ball checked: at ({c[0]:.2f}, {c[1]:.2f}), '
                 f'{math.hypot(c[0] - hint[0], c[1] - hint[1]) * 100:.0f} cm from the hint')
        return (c[0], c[1]), '', cands
    cands = ball_detector.ball_candidates(node, frame, n=5, exclude=exclude)
    if not cands:
        log.info('Ball not in view: searching')
        ball_detector.FLOOR_FRAME = frame
        if ball_search.scan_for_ball(node, exclude=exclude) is None:
            return None, 'ball not found', []
        cands = ball_detector.ball_candidates(node, frame, n=5, exclude=exclude)
        if not cands:
            return None, 'ball not confirmed after the search', []
    if len(cands) > 1:
        listed = ', '.join(f'({c[0]:.2f}, {c[1]:.2f})' for c in cands)
        return None, (f'{len(cands)} ball-like things in view: {listed}. Take away the ones that '
                      'aren\'t the ball, or say which it is'), cands
    return (cands[0][0], cands[0][1]), '', cands


REMEASURE_RADIUS = 0.30     # m: the ball re-measured after the drive must be this close to the first look


def remeasure_ball(node, frame, ball, exclude):
    """(the ball re-measured from where the robot is now, near ball, or None; why
    not). After the drive to staging the ball is ~1 m away, so this is more
    accurate than the first look (R3: ~12 cm apart); the shot is aimed from it.
    The club is tucked first: a stowed arm (safe to drive with) hangs across the
    camera's view of the ball. The drive leaves the driver in navigation mode,
    where head moves are ignored, so it switches back first (without that the
    head stays where it was and can miss the ball: the sim's first game)."""
    from mini_golf.manipulation import arm
    from mini_golf.perception import ball_detector, head
    node.switch_to_position_mode()
    if not arm.is_tucked(node):
        arm.tuck(node)
    head.look_at(node, (ball[0], ball[1], ball_detector.BALL_RADIUS), frame)
    m = ball_detector.measure_ball(node, frame=frame, n=5, exclude=exclude, near=ball,
                                   near_radius=REMEASURE_RADIUS)
    if m is None:
        return None, (f'the ball isn\'t within {REMEASURE_RADIUS * 100:.0f} cm of where it was seen '
                      f'({ball[0]:.2f}, {ball[1]:.2f}) after the drive')
    return (m.x, m.y), ''


def picture(node, rec, name, frame, ball=None, candidates=(), expected=None, pin=None):
    """Save what the camera sees now in rec, with the ball (green), the other
    candidates (red), where the ball was expected (yellow) and the pin (blue)."""
    from mini_golf.perception import ball_detector
    marks = [('candidate', c[:2], f'{c[0]:.2f},{c[1]:.2f}') for c in candidates
             if ball is None or math.hypot(c[0] - ball[0], c[1] - ball[1]) > 0.03]
    if expected is not None:
        marks.append(('expected', expected, 'expected'))
    if ball is not None:
        marks.append(('ball', ball, 'ball'))
    if pin is not None:
        marks.append(('pin', pin, 'pin'))
    try:
        img = ball_detector.annotated_picture(node, marks, frame)
        if img is not None:
            rec.image(name, img)
    except Exception as e:                       # a picture must never stop a run
        node.get_logger().warn(f'log: no picture {name} ({e})')


def look_logger(node, rec, prefix=''):
    """An on_look for approach.align that logs each look (event and picture)."""
    def on_look(step, base_excl):
        rec.event('look', **step)
        pin_base = (base_excl[0].x, base_excl[0].y) if base_excl else None
        picture(node, rec, f'{prefix}look{step["look"]:02d}', 'base_link', ball=step['ball'],
                candidates=step.get('candidates', ()), expected=step['expected'], pin=pin_base)
    return on_look


# --- the stroke ---

def play_stroke(node, target, frame, rec, hint=None, given_ball=None, ask=True, swing_shot=True,
                use_pin=True):
    """One stroke at the pin near target ((x, y) in frame). hint: a
    ball_search.Hint from the last stroke, or None; given_ball: a rough (x, y)
    a person gave (checked with the camera), or None; ask: ask the person when
    the ball is stuck, lost or the hit is unclear; swing_shot=False stops after
    lining up (a dry run). Needs ball_detector.setup(node) and goal.setup(node).
    Every step is logged in rec (a stroke is started in it). Returns a StrokeResult."""
    from mini_golf.game import help, hit
    from mini_golf.manipulation import arm, swing
    from mini_golf.navigation import approach, goal
    from mini_golf.perception import ball_detector, ball_search, tracker
    log = node.get_logger()
    start_pose = goal.world_pose(node, frame)
    rec.stroke(target=target, frame=frame, start_pose=start_pose, hint=hint, given_ball=given_ball,
               driver='nav2' if course.uses_nav2() else 'odom_drive')

    def done(result, ball, reason, next_hint=None):
        rec.update(result=result, reason=reason, ball_after=ball)
        log.info(f'Stroke {rec.data["strokes"][-1]["number"]}: {result.upper()}'
                 + (f' ({reason})' if reason else ''))
        try:
            arm.tuck(node)
        except Exception as e:
            log.warn(f'stroke: tuck failed ({e})')
        if next_hint is None and ball is not None:
            next_hint = ball_search.Hint(tuple(ball), None, ball_search.MIN_SPREAD)
        return StrokeResult(result, ball, next_hint, reason)

    # 1. the pin
    exclude, pin = [], tuple(target)
    if use_pin:
        pin, est = locate_pin(node, target, frame)
        exclude = [ball_detector.pin_exclusion(pin[0], pin[1], course.TARGET_SHAPE)]
        rec.update(pin=pin, pin_estimate=est)
        picture(node, rec, 'pin', frame, pin=pin)

    # 2. the ball
    if hint is not None:
        found = ball_search.find_ball_from_hint(node, hint, frame, exclude, ask=ask)
        rec.update(search=found)
        ball, why, cands = found.ball, f'not found ({found.how})', []
    else:
        ball, why, cands = find_ball_in_view(node, frame, given_ball, exclude)
    rec.update(ball=ball, candidates=cands)
    picture(node, rec, 'ball', frame, ball=ball, candidates=cands, expected=given_ball, pin=pin)
    if ball is None:
        return done('not found', None, why, hint)

    # 3. the shot
    grid = ball_search.obstacle_grid(node, frame)
    rec.grid(grid, name=f'{rec.data["strokes"][-1]["number"]:02d}_obstacles')   # one per stroke
    plan = shot_planner.plan_shot(grid, ball, pin)
    rec.update(plan={'seconds': plan.seconds, 'evaluated': plan.evaluated, 'reason': plan.reason,
                     'top': [{'direction': c.direction, 'speed': c.speed, 'p_hit': c.p_hit,
                              'score': c.score, 'mean_value': c.mean_value,
                              'expected_rest': c.expected_rest, 'stance': c.stance.pose}
                             for c in plan.top]})
    try:
        rec.image('plan', shot_planner.draw(grid.crop(((ball[0] + pin[0]) / 2, (ball[1] + pin[1]) / 2), 6.0),
                                            ball, pin, plan))
    except Exception as e:
        rec.event('no plan picture', error=repr(e))
    if plan.best is None:
        log.error(f'No shot: {plan.reason}')
        if ask:
            help.ask_for_help(node, f'the ball at ({ball[0]:.2f}, {ball[1]:.2f}) is stuck ({plan.reason}): '
                                    'move it somewhere open and press Enter')
        return done('stuck', ball, plan.reason)
    for i, c in enumerate(plan.top, 1):
        log.info(f'shot {i}: {shot_planner.describe(c, ball, pin)}')

    # 4. the drive: the best shot whose staging pose the robot can get to
    chosen = None
    for c in plan.top:
        ok, why = shot.drive_to_staging(node, ball, c.stance.pose, grid)
        rec.event('staging', direction=c.direction, ok=ok, reason=why, pose=goal.world_pose(node, frame))
        if ok:
            chosen = c
            break
        log.warn(f'stroke: staging for {math.degrees(c.direction):.0f} deg failed ({why}); trying the next')
    if chosen is None:
        return done('failed', ball, 'could not drive to any of the shots\' staging poses')
    rec.update(chosen={'direction': chosen.direction, 'speed': chosen.speed, 'p_hit': chosen.p_hit,
                       'stance': chosen.stance.pose})

    # 4b. re-measure the ball from the staging pose and re-aim (R3: ~12 cm off from far)
    close, why = remeasure_ball(node, frame, ball, exclude)
    picture(node, rec, 'close', frame, ball=close, expected=ball, pin=pin)
    if close is None:
        return done('failed', ball, why)
    shift = math.dist(close, ball)
    from mini_golf.game import feasibility
    new_dir, new_speed = reaim(ball, close, pin, chosen.direction, chosen.speed, chosen.p_hit)
    st = feasibility.stance(grid, close, new_dir, bias=MODEL.direction_bias)
    log.info(f'Ball re-measured from staging: ({close[0]:.2f}, {close[1]:.2f}), {shift * 100:.0f} cm from the '
             f'first look; shot {math.degrees(chosen.direction):+.1f} -> {math.degrees(new_dir):+.1f} deg, '
             f'{chosen.speed:.2f} -> {new_speed:.2f} rad/s')
    if shift > REPLAN_SHIFT or not st.ok:
        log.warn(f'stroke: re-planning from the re-measured ball ({"moved " + format(shift, ".2f") + " m" if shift > REPLAN_SHIFT else "the re-aimed stance is blocked"})')
        plan = shot_planner.plan_shot(grid, close, pin)
        if plan.best is None:
            return done('stuck', close, plan.reason)
        c = plan.best
        ok, why = shot.drive_to_staging(node, close, c.stance.pose, grid)
        if not ok:
            return done('failed', close, f'staging for the re-planned shot failed ({why})')
        new_dir, new_speed, st = c.direction, c.speed, c.stance
    ball = close
    chosen = chosen._replace(direction=new_dir, speed=new_speed, stance=st)
    rec.update(ball_close=close, shift=shift, chosen_close={'direction': new_dir, 'speed': new_speed,
                                                            'stance': st.pose})

    # 5. the precise approach
    r = approach.align(node, chosen.stance.pose[2], frame, ball, exclude=exclude,
                       on_look=look_logger(node, rec))
    rec.update(align=r._asdict())
    if not r.ok:
        return done('failed', ball, f'not lined up: {r.reason}')
    log.info(f'Lined up in {r.iterations} looks: heading {math.degrees(r.yaw_error):+.2f} deg, ball '
             f'{r.along * 100:+.1f} cm along / {r.side * 100:+.1f} cm to the side at the last look, '
             f'extension {r.extension:.3f} m; shot {math.degrees(chosen.direction):+.1f} deg at '
             f'{chosen.speed:.2f} rad/s')
    if not swing_shot:
        return done('lined up', ball, 'dry run: no swing')

    # 6. the swing, with the head aimed along the shot and the ball tracked
    tracks = []

    def follow():
        t = tracker.track_shot(node, ball, frame, exclude, decel=MODEL.decel)
        tracks.append(t)
        return t

    def logged(pts, problems):
        rec.save_json('preswing_lidar', {'points_base_link': pts})
        rec.update(preswing_problems=problems)
    result = swing.swing(node, check=preswing.make_check(node, r, on_scan=logged), speed=chosen.speed,
                         measure=True,
                         extension=r.extension,
                         before_downswing=lambda: tracker.aim_before_swing(node, ball, chosen.direction, frame),
                         after_downswing=follow)
    rec.update(swung=result.swung, motion=result.motion)
    if not result.swung:
        return done('failed', ball, 'the pre-swing check called the swing off')
    track = tracks[0] if tracks else None
    if track is None:
        return done('failed', ball, 'no track')
    rec.track(track)

    # 7. the judgement
    j = hit.check_hit(node, track, pin, course.TARGET_SHAPE, frame, exclude, ask=ask)
    rec.update(judgement=j._asdict())
    rest = track.predicted_rest
    next_hint = ball_search.hint_from_track(track)
    picture(node, rec, 'after', frame, ball=rest if track.status == 'stopped' else None, pin=pin)
    return done(j.result, rest, j.reason, next_hint)


def stroke_summary(r, ball_before, target):
    """One line for the log."""
    if r.ball is None:
        return f'{r.result}: {r.reason}'
    d0, d1 = math.dist(ball_before, target), math.dist(r.ball, target)
    return f'{r.result}: the ball {d0:.2f} m -> {d1:.2f} m from the pin ({r.reason})'
