#!/usr/bin/env python3
"""Approach test (N2, N4, N5): find the ball, drive to the staging pose, line up
precisely for a straight shot at the target, and stop. No swing.

Needs the navigation launch (on the real course, the start pose set in RViz;
in the test room with test_room_driver: nav2, launch with use_map:=false) and
the head camera (ros2 launch stretch_core d435i_low_resolution.launch.py).

    python3 ~/mini_golf/scripts/run_approach.py                 # find the ball, target from course.yaml
    python3 ~/mini_golf/scripts/run_approach.py --ball 1.5 -1.0 --target 3.5 0.0
    python3 ~/mini_golf/scripts/run_approach.py --show          # then lower the club to just short of the ball
    python3 ~/mini_golf/scripts/run_approach.py --check         # then the pre-swing check
    python3 ~/mini_golf/scripts/run_approach.py --driver nav2   # test room: drive with Nav2 this time
    python3 ~/mini_golf/scripts/run_approach.py --swing 1.5     # then swing (sim, or R3: not R2)

What happens:
0. The pin is found near the target (camera and lidar) and its white pixels are
   ignored from then on (--no-pin if there is no pin). The ball is checked with
   the camera before anything moves: with --ball, the ball nearest that spot
   within 40 cm (--ball is a hint, not the truth: in R2 a --ball 30 cm off made
   the robot drive over the real ball); without, whatever ball-like thing is in
   view (searching if nothing is). If several ball-like things are in view it
   stops and lists them: say which with --ball X Y.
1. The shot pose for a straight shot (shot.shot_pose: the club head on the
   ball, the robot facing ~28 deg right of the target for the swing's leftward
   bias) and its staging pose (0.5 m back along the heading). The stance is
   checked on the obstacle map (game/feasibility.py, G2: room for the base at
   the shot, pre-impact and staging poses, nothing in the swing arc); if it
   fails, it stops and says why (--no-stance-check to skip).
2. N2: drive there with the club tucked (Nav2 with the ball marked as an
   obstacle, or odometry round it).
3. The ball is re-measured from the staging pose (closer, so more accurate: R3's
   first look was ~12 cm off) and the shot is aimed from there; it stops if the
   ball isn't within 30 cm of the first look.
   N4: turn, choose the arm extension and step forward or back, re-measuring the
   ball each time, until it is 20 cm in front of the club head within 1 cm and
   the heading within 0.5 deg; then the blind 20 cm forward.
   Logs `Lined up: ...` with the errors at the last look and the blind move.
4. --check: N5 (the last look, the blind move's odometry, nothing in the swing
   arc). Put a box in the arc: it must refuse.
5. --show: lower the club at the backswing side, then turn it slowly to
   SHOW_GAP (6 cm) behind the ball. Check with a tape that the club face is
   level with the ball (in line with its middle) and ~6 cm behind it; press
   Enter: it rises and tucks.
6. --swing S: swing at S rad/s at the extension N4 chose, with the pre-swing
   check plugged in (it calls the swing off if it fails). For the simulator and
   R3; R2 only lines up.
Positions are in course.world_frame() (map, or odom in the test room). The run
is logged in output/games/<time>_approach/, with everything needed to work out
afterwards what happened: every log line (log.txt), the robot's pose and joints
at 5 Hz (trace.csv), every look and move with what the camera saw (pictures with
every ball-like thing marked), the obstacle map and the stance (stance.png), the
pre-swing check's lidar scan, and any error or Ctrl-C. Copy output/ off the
robot (tar) after the session.
"""
import argparse
import math
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game import course, feasibility, preswing, shot
from mini_golf.game.help import prompt
from mini_golf.game.record import GameRecord
from mini_golf.manipulation import arm, club, swing
from mini_golf.navigation import approach, goal
from mini_golf.perception import ball_detector, ball_search, head, target_detector
from mini_golf.ros_utils import run_node

VERIFY_RADIUS = 0.40        # m: with --ball, the ball must be seen this close to it
SHOW_GAP = 0.06             # m the club stops behind the ball with --show (N4 is within ~1 cm
                            # plus the blind move: a smaller gap could touch the ball)
SHOW_SPEED = 0.3            # rad/s turning the club towards the ball with --show


def locate_pin(node, target, frame):
    """The pin's (x, y) in frame, measured near the target (camera and lidar),
    or the target itself if neither sees it."""
    head.look_at(node, (target[0], target[1], 0.15), frame)
    est = target_detector.measure_target(node, target, course.TARGET_SHAPE, frame, n=3)
    node.get_logger().info(f'Pin at ({est.x:.2f}, {est.y:.2f}) in {frame} (from {est.source})')
    return (est.x, est.y), est


def find_ball(node, frame, hint, exclude):
    """(ball (x, y) or None, why not, the candidates seen [(x, y, count)]).
    hint: --ball or None."""
    log = node.get_logger()
    if hint is not None:
        head.look_at(node, (hint[0], hint[1], ball_detector.BALL_RADIUS), frame)
        cands = ball_detector.ball_candidates(node, frame, n=5, exclude=exclude)
        near = [c for c in cands if math.hypot(c[0] - hint[0], c[1] - hint[1]) <= VERIFY_RADIUS]
        if not near:
            seen = ', '.join(f'({c[0]:.2f}, {c[1]:.2f})' for c in cands) or 'nothing'
            return None, (f'no ball within {VERIFY_RADIUS * 100:.0f} cm of --ball ({hint[0]:.2f}, '
                          f'{hint[1]:.2f}); seen: {seen}'), cands
        c = min(near, key=lambda c: math.hypot(c[0] - hint[0], c[1] - hint[1]))
        log.info(f'Ball checked: at ({c[0]:.2f}, {c[1]:.2f}), {math.hypot(c[0] - hint[0], c[1] - hint[1]) * 100:.0f} '
                 'cm from --ball')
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
                      'aren\'t the ball, or say which it is with --ball X Y'), cands
    return (cands[0][0], cands[0][1]), '', cands


def show(node, result):
    """Lower the club at the backswing side and turn it to SHOW_GAP behind the ball."""
    wrist, reach = preswing.club_geometry(result.extension, club.CLUB)
    yaw = -math.asin(min(1.0, SHOW_GAP / reach))       # the head SHOW_GAP behind impact
    swing.get_ready(node, extension=result.extension)
    arm.move(node, {'joint_wrist_yaw': yaw}, velocity=SHOW_SPEED, min_lift=swing.SWING_MIN_LIFT)
    prompt(node, f'Check: the club face should be level with the ball and about {SHOW_GAP * 100:.0f} cm '
                 'behind it (measure with a tape). Press Enter to raise and tuck the club')
    swing.follow_through(node)


def run(node, given_ball, given_target, do_show, do_check, driver, blind, swing_speed=None,
        stance_check=True, use_pin=True, argv=None):
    """Everything is logged in output/games/<time>_approach/ (copy that folder off
    the robot to work on a failure): game.json (every step, each look's data),
    log.txt (every log line), trace.csv (the robot's pose, odometry and joints at
    5 Hz for the whole run), pictures of what the camera saw (the start, each
    look, with every ball-like thing marked), the obstacle map, the lidar scan
    of the pre-swing check, and any error or Ctrl-C with its traceback."""
    rec = GameRecord('approach', note=' '.join(argv or []))
    rec.capture_logs(node)
    log = node.get_logger()
    with rec.guard():
        return _run(node, rec, log, given_ball, given_target, do_show, do_check, driver, blind,
                    swing_speed, stance_check, use_pin)


REMEASURE_RADIUS = 0.30     # m: the ball re-measured after the drive must be this close to the first look


def remeasure_ball(node, frame, ball, exclude):
    """(the ball re-measured from where the robot is now, near ball, or None; why
    not). After the drive to staging the ball is ~1 m away, so this is more
    accurate than the first look (R3: ~12 cm apart); the shot is aimed from it.
    The club is tucked first: a stowed arm (safe to drive with) hangs across the
    camera's view of the ball."""
    if not arm.is_tucked(node):
        arm.tuck(node)
    head.look_at(node, (ball[0], ball[1], ball_detector.BALL_RADIUS), frame)
    m = ball_detector.measure_ball(node, frame=frame, n=5, exclude=exclude, near=ball,
                                   near_radius=REMEASURE_RADIUS)
    if m is None:
        return None, (f'the ball isn\'t within {REMEASURE_RADIUS * 100:.0f} cm of where it was seen '
                      f'({ball[0]:.2f}, {ball[1]:.2f}) after the drive')
    return (m.x, m.y), ''


def _picture(node, rec, name, frame, ball=None, candidates=(), expected=None, pin=None):
    """Save what the camera sees now, with the ball, the other candidates, where
    the ball was expected and the pin marked."""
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
    except Exception as e:                       # a picture must never stop the run
        node.get_logger().warn(f'log: no picture {name} ({e})')


def _run(node, rec, log, given_ball, given_target, do_show, do_check, driver, blind, swing_speed,
         stance_check, use_pin):
    ball_detector.setup(node)
    goal.setup(node)
    if driver is not None:
        course.TEST_ROOM_DRIVER = driver
    frame = course.world_frame()
    rec.start_trace(node, frame)
    if given_target is not None:
        target = given_target
    else:
        target = course.target_position(None if course.USE_MAP else goal.world_pose(node, frame))
    start_pose = goal.world_pose(node, frame)
    rec.stroke(given_ball=given_ball, target=target, frame=frame, start_pose=start_pose,
               driver='nav2' if course.uses_nav2() else 'odom_drive', show=do_show, check=do_check,
               swing_speed=swing_speed, stance_check=stance_check, use_pin=use_pin)
    exclude, pin = [], None
    if use_pin:
        pin, est = locate_pin(node, target, frame)
        exclude = [ball_detector.pin_exclusion(pin[0], pin[1], course.TARGET_SHAPE)]
        rec.update(pin=pin, pin_estimate=est)
        _picture(node, rec, 'pin', frame, pin=pin)
    ball, why, cands = find_ball(node, frame, given_ball, exclude)
    rec.update(ball=ball, start_candidates=cands, find_ball_problem=why or None)
    _picture(node, rec, 'start', frame, ball=ball, candidates=cands, expected=given_ball, pin=pin)
    if ball is None:
        log.error(f'Not driving: {why}')
        rec.finish(result='ball not found', reason=why)
        return False
    pose = shot.shot_pose(ball, target)
    log.info(f'Ball ({ball[0]:.2f}, {ball[1]:.2f}), target ({target[0]:.2f}, {target[1]:.2f}) in {frame}; '
             f'shot pose ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.1f} deg), '
             f'driving with {"Nav2" if course.uses_nav2() else "odometry"}')
    rec.update(shot_pose=pose, staging=shot.staging_pose(pose), pre_impact=shot.pre_impact_pose(pose))

    grid = None
    if stance_check:
        grid = ball_search.obstacle_grid(node, frame)
        rec.grid(grid)
        st = feasibility.stance(grid, ball, math.atan2(target[1] - ball[1], target[0] - ball[0]))
        rec.update(stance_ok=st.ok, stance_problems=st.problems)
        _stance_picture(rec, grid, start_pose, ball, pose, target)
        if not st.ok:
            for p in st.problems:
                log.error(f'Stance: {p}')
            log.error('Not driving: this straight shot can\'t be played from here (G3 would pick '
                      'another direction); move the ball or the obstacle, or --no-stance-check')
            rec.finish(result='bad stance', problems=st.problems)
            return False
        log.info('Stance: ok (room for the base, nothing in the swing arc)')
    rec.event('staging start', pose=goal.world_pose(node, frame))
    ok, why = shot.drive_to_staging(node, ball, pose, grid)
    rec.event('staging', ok=ok, reason=why, pose=goal.world_pose(node, frame),
              odom=tuple(node.get_robot_floor_pose_xya()[0]))
    if not ok:
        log.error(f'Staging failed: {why}')
        rec.finish(result='staging failed', reason=why)
        return False

    # Re-measure the ball from here (R3: the first look, from further away, was
    # ~12 cm off) and aim the straight shot at the target from where it really is.
    close, why = remeasure_ball(node, frame, ball, exclude)
    rec.update(ball_close=close, remeasure_problem=why or None)
    _picture(node, rec, 'close', frame, ball=close, expected=ball, pin=pin)
    if close is None:
        log.error(f'Not lined up: {why}')
        arm.tuck(node)
        rec.finish(result='ball lost after staging', reason=why)
        return False
    shift = math.dist(close, ball)
    pose_was, ball = pose, close
    pose = shot.shot_pose(ball, target)
    log.info(f'Ball re-measured from staging: ({ball[0]:.2f}, {ball[1]:.2f}), {shift * 100:.0f} cm from the '
             f'first look; shot heading {math.degrees(pose[2]):.1f} deg (was {math.degrees(pose_was[2]):.1f})')
    rec.update(shot_pose_close=pose)

    def on_look(step, base_excl):
        rec.event('look', **step)
        pin_base = (base_excl[0].x, base_excl[0].y) if base_excl else None
        _picture(node, rec, f'look{step["look"]:02d}', 'base_link', ball=step['ball'],
                 candidates=step.get('candidates', ()), expected=step['expected'], pin=pin_base)

    r = approach.align(node, pose[2], frame, ball, blind=blind, exclude=exclude, on_look=on_look)
    rec.update(align=r._asdict(), robot=goal.world_pose(node, frame))
    if not r.ok:
        log.error(f'NOT lined up: {r.reason}')
        arm.tuck(node)
        rec.finish(result='not lined up', reason=r.reason)
        return False
    blind_txt = ('no blind move' if r.blind_commanded is None else
                 f'blind move {r.blind_commanded * 100:.1f} cm (odometry {r.blind_moved * 100:.1f} cm)')
    log.info(f'Lined up in {r.iterations} looks: heading {math.degrees(r.yaw_error):+.2f} deg, '
             f'ball {r.along * 100:+.1f} cm along / {r.side * 100:+.1f} cm to the side at the last look, '
             f'extension {r.extension:.3f} m, {blind_txt}')
    problems = None
    if do_check:
        (pts,) = _scan(node)
        rec.save_json('preswing_lidar', {'points_base_link': pts})
        problems = preswing.check(r, club.CLUB, pts, swing.BACKSWING_YAW, swing.IMPACT_YAW)
        for p in problems:
            log.warn(f'pre-swing check: {p}')
        log.info('pre-swing check: ' + ('ok' if not problems else f'{len(problems)} problem(s)'))
        rec.update(preswing_problems=problems)
    if do_show:
        show(node, r)
        rec.event('show done', joints=dict(zip(node.joint_state.name, node.joint_state.position))
                  if getattr(node, 'joint_state', None) is not None else None)
    elif swing_speed is not None:
        result = swing.swing(node, check=preswing.make_check(node, r), speed=swing_speed,
                             measure=True, extension=r.extension)
        log.info(f'Swing: {"swung" if result.swung else "called off by the pre-swing check"}')
        rec.update(swung=result.swung, motion=result.motion)
        rec.finish(result='swung' if result.swung else 'swing called off', problems=problems)
        return result.swung
    else:
        arm.tuck(node)
    rec.finish(result='lined up', problems=problems)
    return True


def _stance_picture(rec, grid, robot, ball, pose, target):
    """The obstacle map round the shot: the robot now (blue), the ball (green),
    the shot, pre-impact and staging poses (orange), the target (red)."""
    try:
        import cv2
        from mini_golf.world import obstacles

        def extra(img, to_px):
            for p in (pose, shot.pre_impact_pose(pose), shot.staging_pose(pose)):
                c = to_px(p[0], p[1])
                cv2.circle(img, c, int(0.27 / grid.resolution * 4), (0, 140, 255), 1)
                cv2.line(img, c, to_px(p[0] + 0.3 * math.cos(p[2]), p[1] + 0.3 * math.sin(p[2])),
                         (0, 140, 255), 1)
            cv2.drawMarker(img, to_px(*target), (0, 0, 220), cv2.MARKER_STAR, 12, 2)
        crop = grid.crop(((ball[0] + target[0]) / 2, (ball[1] + target[1]) / 2), 6.0)
        rec.image('stance', obstacles.draw(crop, robot, [ball], extra=extra))
    except Exception as e:
        rec.event('no stance picture', error=repr(e))


def _scan(node):
    from mini_golf.perception import target_detector
    pts, _, _ = target_detector.lidar_points(node, 'base_link')
    return (pts,)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Drive to the ball and line up precisely (no swing).')
    p.add_argument('--ball', nargs=2, type=float, metavar=('X', 'Y'),
                   help='where the ball is (world frame): checked with the camera, which must see '
                        'it within 40 cm')
    p.add_argument('--target', nargs=2, type=float, metavar=('X', 'Y'),
                   help='the target in the world frame (default: course.yaml)')
    p.add_argument('--show', action='store_true', help='lower the club to just short of the ball')
    p.add_argument('--check', action='store_true', help='run the pre-swing check (N5)')
    p.add_argument('--driver', choices=course.TEST_ROOM_DRIVERS,
                   help="test room: override course.yaml's test_room_driver")
    p.add_argument('--no-blind', action='store_true', help="don't make the blind move at the end")
    p.add_argument('--swing', type=float, metavar='S', help='then swing at S rad/s (sim, or R3)')
    p.add_argument('--no-stance-check', action='store_true', help="don't check the stance (G2) first")
    p.add_argument('--no-pin', action='store_true', help="there's no pin at the target (don't look for it)")
    a = p.parse_args()
    run_node('approach_test', run, tuple(a.ball) if a.ball else None,
             tuple(a.target) if a.target else None, a.show, a.check, a.driver, not a.no_blind, a.swing,
             not a.no_stance_check, not a.no_pin, sys.argv[1:])
