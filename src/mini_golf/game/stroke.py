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
     it swings regardless, with the best shot among the stances without room
     (forced_plan);
  4. the drive to the staging pose (game/shot.drive_to_staging) for the best
     shot, or the next ones if the drive fails;
  5. the precise approach (navigation/approach.align), the 20 cm blind move;
  6. the swing at the chosen speed and the extension the approach chose, with
     the pre-swing check (game/preswing) plugged in; the head is aimed along the
     shot before the downswing and the ball is tracked (perception/tracker)
     while the club stays down. If the check calls the swing off because the
     lidar sees something in the swing arc (R4: a box's side the first look
     couldn't see, right by the stance), the club is tucked, the lidar's view
     from here is added to the obstacle map (refresh_grid), and the shot is
     planned again from the ball (still where it was): back to 3, at most
     MAX_REPLANS times;
  7. the judgement (game/hit.check_hit: from the track, and a look for the ball
     if the track lost it; the person is asked when it's unsure, if ask).
The club is tucked at the end, whatever happened.
"""
import math
from collections import namedtuple

from mini_golf.game import course, preswing, shot, shot_planner
from mini_golf.game.shot_model import MODEL

StrokeResult = namedtuple('StrokeResult', 'result ball hint reason')
REACH_MARGIN = 0.5          # m beyond the shot's calibrated roll: the farthest the ball can be
DECOY_LOOK_FRAMES = 3       # frames of the look along the shot before the downswing
REPLAN_SHIFT = 0.25         # m: if the close look moves the ball more than this, re-plan the shot
MAX_REPLANS = 2             # re-plans after the pre-swing check finds something in the swing arc
REFRESH_SECONDS = 1.5       # s of lidar scans added to the map before a re-plan


def refresh_grid(node, frame, grid, seconds=REFRESH_SECONDS):
    """grid with the lidar's view from where the robot is now folded in (new
    returns marked, beams through old marks clearing them), as a new grid, and
    how many obstacle cells it gained. Call with the club tucked (high, out of
    the lidar's plane), so the club isn't marked."""
    import time
    from mini_golf.world import obstacles
    om = obstacles.ObstacleMap(node, frame, use_map=False)
    om.grid = grid.copy()
    before = int(om.grid.occupied().sum())
    end = time.time() + seconds
    while time.time() < end:
        om.update()
        time.sleep(0.2)
    new = om.snapshot()
    return new, int(new.occupied().sum()) - before


def arc_blocked(problems):
    """True if the pre-swing check's problems are something in the swing arc
    (a re-plan can go round it; a ball off or a bad blind move it can't)."""
    return bool(problems) and all('swing arc' in p for p in problems)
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


CENTRED_RADIUS = 0.25       # m round the first look's ball for the centred measurement


def centred(node, frame, ball, exclude):
    """The ball measured again with the head pointed at it (or ball as it was).
    R4: a ball far off the picture's centre (20-37 deg) came out ~7 cm too close
    and 4-10 cm to the left at 1.2-1.8 m; pointed at, within ~1 cm."""
    from mini_golf.perception import ball_detector, head
    head.look_at(node, (ball[0], ball[1], ball_detector.BALL_RADIUS), frame)
    m = ball_detector.measure_ball(node, frame=frame, n=5, exclude=exclude, near=ball,
                                   near_radius=CENTRED_RADIUS)
    if m is None:
        return ball
    moved = math.dist((m.x, m.y), ball)
    if moved > 0.02:
        node.get_logger().info(f'Ball measured with the head on it: ({m.x:.2f}, {m.y:.2f}), '
                               f'{moved * 100:.0f} cm from the first look')
    return (m.x, m.y)


def find_ball_in_view(node, frame, hint, exclude, ask=False):
    """(ball (x, y) or None, why not, the candidates seen [(x, y, count)]). With
    hint (a rough position a person gave), the ball nearest it within
    VERIFY_RADIUS; without, the one ball-like thing in view (searching if there
    is none). With several: if ask, the person says which (the others are then
    remembered as decoys by the caller); else it refuses."""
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
        if ask:
            from mini_golf.game import help
            numbered = ', '.join(f'{i}: ({c[0]:.2f}, {c[1]:.2f})' for i, c in enumerate(cands, 1))
            answer = help.ask_for_help(
                node, f'{len(cands)} ball-like things in view ({numbered}, in {frame}: x ahead, y left '
                      'of where the robot started). Type the number of the ball, or s to stop',
                choices=[str(i) for i in range(1, len(cands) + 1)] + ['s'])
            if answer not in (None, 's'):
                c = cands[int(answer) - 1]
                log.info(f'Ball: ({c[0]:.2f}, {c[1]:.2f}), as the person said')
                return (c[0], c[1]), '', cands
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
    if m is not None:
        return (m.x, m.y), ''
    # Not near the first look, but the camera may see it elsewhere (R3: the first
    # look, at the picture's edge ~1.6 m away, was over 30 cm off): trust the camera
    # when there is one ball-like thing in view.
    sole, cands = ball_detector.sole_ball(node, frame, n=5, exclude=exclude)
    if sole is not None:
        node.get_logger().warn(f'remeasure: the ball is at ({sole[0]:.2f}, {sole[1]:.2f}), '
                               f'{math.dist(sole, ball) * 100:.0f} cm from the first look; '
                               'using what the camera sees now')
        return sole, ''
    far = f'the ball isn\'t within {REMEASURE_RADIUS * 100:.0f} cm of where it was seen ({ball[0]:.2f}, ' \
          f'{ball[1]:.2f}) after the drive'
    if cands:
        listed = ', '.join(f'({c[0]:.2f}, {c[1]:.2f})' for c in cands)
        return None, f'{far}, and {len(cands)} ball-like things are in view: {listed}'
    return None, far


def learn_decoys(node, rec, places, ball, exclude, pin=None):
    """Remember the places [(x, y, ...)] that aren't the ball as decoys, and add
    them to exclude (a list, changed in place: the detection that uses it
    ignores them from now on)."""
    from mini_golf.perception import decoys
    added = decoys.remember(node, places, ball, pin)
    if added:
        exclude += decoys.exclusions(node)[-len(added):]
        rec.event('decoys', added=added, known=decoys.known(node))
    return added


def next_hint(track, ball, expected_rest, max_reach):
    """The hint for finding the ball after the shot: the track's, unless the
    track ended far from anywhere the shot could have sent it (it locked onto
    something else); then the planned rest, widened."""
    from mini_golf.perception import ball_search
    h = ball_search.hint_from_track(track)
    if expected_rest is None or math.dist(h.rest, ball) <= max_reach:
        return h
    return ball_search.Hint(tuple(expected_rest), None, max(h.spread, 0.5))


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
    from mini_golf.game import hit
    from mini_golf.manipulation import arm
    from mini_golf.navigation import goal
    from mini_golf.perception import ball_detector, ball_search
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

    # 1. the pin (and the decoys remembered from earlier strokes: perception/decoys.py)
    from mini_golf.perception import decoys
    exclude, pin = [], tuple(target)
    if use_pin:
        pin, est = locate_pin(node, target, frame)
        exclude = [ball_detector.pin_exclusion(pin[0], pin[1], course.TARGET_SHAPE)]
        rec.update(pin=pin, pin_estimate=est)
        picture(node, rec, 'pin', frame, pin=pin)
    exclude += decoys.exclusions(node)

    # 2. the ball
    if hint is not None:
        found = ball_search.find_ball_from_hint(node, hint, frame, exclude, ask=ask)
        rec.update(search=found)
        ball, why, cands = found.ball, f'not found ({found.how})', []
    else:
        ball, why, cands = find_ball_in_view(node, frame, given_ball, exclude, ask=ask)
    rec.update(ball=ball, candidates=cands)
    picture(node, rec, 'ball', frame, ball=ball, candidates=cands, expected=given_ball, pin=pin)
    if ball is None:
        return done('not found', None, why, hint)
    learn_decoys(node, rec, cands, ball, exclude, pin)
    first = ball
    ball = centred(node, frame, ball, exclude)      # before planning: the first look may be off-centre
    rec.update(ball=ball, ball_first_look=first)

    # 3. the shot
    number = rec.data["strokes"][-1]["number"]
    grid = ball_search.obstacle_grid(node, frame)
    rec.grid(grid, name=f'{number:02d}_obstacles')   # one per stroke

    def make_plan(grid, ball, tag=''):
        plan = forced_plan(log, rec, grid, ball, pin)
        rec.update(**{'plan' + tag: {
            'seconds': plan.seconds, 'evaluated': plan.evaluated, 'reason': plan.reason,
            'top': [{'direction': c.direction, 'speed': c.speed, 'p_hit': c.p_hit,
                     'score': c.score, 'mean_value': c.mean_value,
                     'expected_rest': c.expected_rest, 'stance': c.stance.pose}
                    for c in plan.top]}})
        try:
            rec.image('plan' + tag, shot_planner.draw(grid.crop(((ball[0] + pin[0]) / 2,
                                                                  (ball[1] + pin[1]) / 2), 6.0),
                                                       ball, pin, plan))
        except Exception as e:
            rec.event('no plan picture', error=repr(e))
        for i, c in enumerate(plan.top, 1):
            log.info(f'shot {i}: {shot_planner.describe(c, ball, pin)}')
        return plan

    def stuck(plan, ball):
        log.error(f'No shot: {plan.reason}')
        return done('stuck', ball, plan.reason)

    plan = make_plan(grid, ball)
    if plan.best is None:
        return stuck(plan, ball)
    replans = 0
    state = {'ball': ball}
    while True:
        swung, out = _attempt(node, rec, log, frame, pin, exclude, grid, plan, swing_shot, done, state)
        ball = state['ball']                             # the re-measured ball
        if out is not None:
            return out                                   # finished (failed, lined up, ...)
        if swung is not None:
            result, tracks, ball, chosen = swung
            break
        # the pre-swing check saw something in the swing arc: look again, plan again
        if replans >= MAX_REPLANS:
            return done('failed', ball, f'the pre-swing check called the swing off ({replans} re-plans '
                                        'already: something is still in the swing arc)')
        replans += 1
        grid, added = refresh_grid(node, frame, grid)
        rec.grid(grid, name=f'{number:02d}_obstacles_replan{replans}')
        rec.event('replan', n=replans, cells_added=added, ball=ball)
        log.warn(f'stroke: something is in the swing arc: the lidar\'s view from here adds {added} '
                 f'obstacle cells to the map; planning again from the ball at ({ball[0]:.2f}, '
                 f'{ball[1]:.2f}) (re-plan {replans} of {MAX_REPLANS})')
        plan = make_plan(grid, ball, f'_replan{replans}')
        if plan.best is None:
            return stuck(plan, ball)

    track = tracks[0] if tracks else None
    if track is None:
        return done('failed', ball, 'no track')
    rec.track(track)

    # 7. the judgement
    from mini_golf.perception import decoys
    j = hit.check_hit(node, track, pin, course.TARGET_SHAPE, frame, exclude, ask=ask,
                      slivers=decoys.pin_slivers(node))
    rec.update(judgement=j._asdict())
    rest = track.predicted_rest
    reach = MODEL.distance(chosen.speed) + REACH_MARGIN
    hint_next = next_hint(track, ball, getattr(chosen, 'expected_rest', None), reach)
    picture(node, rec, 'after', frame, ball=rest if track.status == 'stopped' else None, pin=pin)
    return done(j.result, rest, j.reason, hint_next)


def forced_plan(log, rec, grid, ball, pin):
    """shot_planner.plan_shot, but a stuck ball (no direction with room for the
    robot and the swing) is played anyway (R5: swing regardless instead of
    asking for help): the best shot among the stances that aren't ok."""
    plan = shot_planner.plan_shot(grid, ball, pin)
    if plan.best is not None:
        return plan
    log.warn(f'stroke: {plan.reason}: swinging regardless (the best shot without room)')
    rec.event('forced shot', reason=plan.reason, ball=ball)
    return shot_planner.plan_shot(grid, ball, pin, force=True)


def _attempt(node, rec, log, frame, pin, exclude, grid, plan, swing_shot, done, state):
    """Steps 4-6 of play_stroke for plan: drive, re-measure, line up, swing.
    Returns (swung, out): out is a StrokeResult when the stroke is over without a
    swing (or a dry run); swung is (swing result, tracks, ball, chosen) after a
    swing; both None when the pre-swing check found something in the swing arc
    (the club is tucked again: re-plan). state['ball']: the ball, updated to the
    re-measured one."""
    ball = state['ball']
    from mini_golf.manipulation import swing
    from mini_golf.navigation import approach, goal
    from mini_golf.perception import ball_detector, decoys, tracker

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
        return None, done('failed', ball, 'could not drive to any of the shots\' staging poses')
    rec.update(chosen={'direction': chosen.direction, 'speed': chosen.speed, 'p_hit': chosen.p_hit,
                       'stance': chosen.stance.pose})

    # 4b. re-measure the ball from the staging pose and re-aim (R3: ~12 cm off from far)
    close, why = remeasure_ball(node, frame, ball, exclude)
    picture(node, rec, 'close', frame, ball=close, expected=ball, pin=pin)
    if close is None:
        return None, done('failed', ball, why)
    shift = math.dist(close, ball)
    from mini_golf.game import feasibility
    new_dir, new_speed = reaim(ball, close, pin, chosen.direction, chosen.speed, chosen.p_hit)
    st = feasibility.stance(grid, close, new_dir, bias=MODEL.direction_bias,
                            arc_grid=feasibility.without_pin(grid, pin))
    log.info(f'Ball re-measured from staging: ({close[0]:.2f}, {close[1]:.2f}), {shift * 100:.0f} cm from the '
             f'first look; shot {math.degrees(chosen.direction):+.1f} -> {math.degrees(new_dir):+.1f} deg, '
             f'{chosen.speed:.2f} -> {new_speed:.2f} rad/s')
    if shift > REPLAN_SHIFT or not st.ok:
        log.warn(f'stroke: re-planning from the re-measured ball ({"moved " + format(shift, ".2f") + " m" if shift > REPLAN_SHIFT else "the re-aimed stance is blocked"})')
        plan = forced_plan(log, rec, grid, close, pin)
        if plan.best is None:
            return None, done('stuck', close, plan.reason)
        c = plan.best
        ok, why = shot.drive_to_staging(node, close, c.stance.pose, grid)
        if not ok:
            return None, done('failed', close, f'staging for the re-planned shot failed ({why})')
        new_dir, new_speed, st = c.direction, c.speed, c.stance
    ball = state['ball'] = close
    chosen = chosen._replace(direction=new_dir, speed=new_speed, stance=st)
    rec.update(ball_close=close, shift=shift, chosen_close={'direction': new_dir, 'speed': new_speed,
                                                            'stance': st.pose})

    # 5. the precise approach
    r = approach.align(node, chosen.stance.pose[2], frame, ball, exclude=exclude,
                       on_look=look_logger(node, rec))
    rec.update(align=r._asdict())
    if not r.ok:
        return None, done('failed', ball, f'not lined up: {r.reason}')
    log.info(f'Lined up in {r.iterations} looks: heading {math.degrees(r.yaw_error):+.2f} deg, ball '
             f'{r.along * 100:+.1f} cm along / {r.side * 100:+.1f} cm to the side at the last look, '
             f'extension {r.extension:.3f} m; shot {math.degrees(chosen.direction):+.1f} deg at '
             f'{chosen.speed:.2f} rad/s')
    if not swing_shot:
        return None, done('lined up', ball, 'dry run: no swing')

    # 6. the swing, with the head aimed along the shot and the ball tracked from
    # the moment the club passes it (R4: tracking began ~2 s late)
    import threading
    tracks = []
    tracking = {}
    reach = MODEL.distance(chosen.speed) + REACH_MARGIN

    def aim():
        tracker.aim_before_swing(node, ball, chosen.direction, frame)
        # what the camera sees along the shot that isn't the ball: never track it
        try:
            cands = ball_detector.ball_candidates(node, frame, n=DECOY_LOOK_FRAMES, exclude=exclude)
            learn_decoys(node, rec, cands, ball, exclude, pin)
        except Exception as e:
            log.warn(f'stroke: no decoy look ({e})')

    def start_tracking():
        ready = threading.Event()

        def run():
            try:
                tracking['track'] = tracker.track_shot(node, ball, frame, exclude, decel=MODEL.decel,
                                                       max_reach=reach, head_ready=ready,
                                                       ignore=decoys.pin_slivers(node))
            except BaseException as e:           # re-raised in follow()
                tracking['error'] = e
        th = threading.Thread(target=run, daemon=True)
        tracking.update(thread=th, ready=ready)
        th.start()

    def follow():
        if 'thread' not in tracking:             # the impact wasn't seen: start now
            start_tracking()
        tracking['ready'].set()                  # the arm has stopped: the head may follow
        tracking['thread'].join()
        if 'error' in tracking:
            raise tracking['error']
        t = tracking.get('track')
        tracks.append(t)
        return t

    checked = []

    def logged(pts, problems):
        checked[:] = problems
        n = sum(1 for e in rec.data['events'] if e.get('what') == 'replan')
        rec.save_json('preswing_lidar' + (f'_replan{n}' if n else ''), {'points_base_link': pts})
        rec.update(preswing_problems=problems)
    result = swing.swing(node, check=preswing.make_check(node, r, on_scan=logged, pin=pin, frame=frame), speed=chosen.speed,
                         measure=True,
                         extension=r.extension,
                         before_downswing=aim, at_impact=start_tracking, after_downswing=follow)
    rec.update(swung=result.swung, motion=result.motion)
    if not result.swung:
        if arc_blocked(checked):
            return None, None                            # re-plan round it
        return None, done('failed', ball, 'the pre-swing check called the swing off')
    return (result, tracks, ball, chosen), None


def stroke_summary(r, ball_before, target):
    """One line for the log."""
    if r.ball is None:
        return f'{r.result}: {r.reason}'
    d0, d1 = math.dist(ball_before, target), math.dist(r.ball, target)
    return f'{r.result}: the ball {d0:.2f} m -> {d1:.2f} m from the pin ({r.reason})'
