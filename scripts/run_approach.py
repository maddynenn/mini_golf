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
3. N4: turn, set the arm extension and step forward or back, re-measuring the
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
is logged in output/games/<time>_approach/.
"""
import argparse
import math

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
    return (est.x, est.y)


def find_ball(node, frame, hint, exclude):
    """(ball (x, y) or None, why not). hint: --ball or None."""
    log = node.get_logger()
    if hint is not None:
        head.look_at(node, (hint[0], hint[1], ball_detector.BALL_RADIUS), frame)
        cands = ball_detector.ball_candidates(node, frame, n=5, exclude=exclude)
        near = [c for c in cands if math.hypot(c[0] - hint[0], c[1] - hint[1]) <= VERIFY_RADIUS]
        if not near:
            seen = ', '.join(f'({c[0]:.2f}, {c[1]:.2f})' for c in cands) or 'nothing'
            return None, (f'no ball within {VERIFY_RADIUS * 100:.0f} cm of --ball ({hint[0]:.2f}, '
                          f'{hint[1]:.2f}); seen: {seen}')
        c = min(near, key=lambda c: math.hypot(c[0] - hint[0], c[1] - hint[1]))
        log.info(f'Ball checked: at ({c[0]:.2f}, {c[1]:.2f}), {math.hypot(c[0] - hint[0], c[1] - hint[1]) * 100:.0f} '
                 'cm from --ball')
        return (c[0], c[1]), ''
    cands = ball_detector.ball_candidates(node, frame, n=5, exclude=exclude)
    if not cands:
        log.info('Ball not in view: searching')
        ball_detector.FLOOR_FRAME = frame
        if ball_search.scan_for_ball(node, exclude=exclude) is None:
            return None, 'ball not found'
        cands = ball_detector.ball_candidates(node, frame, n=5, exclude=exclude)
        if not cands:
            return None, 'ball not confirmed after the search'
    if len(cands) > 1:
        listed = ', '.join(f'({c[0]:.2f}, {c[1]:.2f})' for c in cands)
        return None, (f'{len(cands)} ball-like things in view: {listed}. Take away the ones that '
                      'aren\'t the ball, or say which it is with --ball X Y')
    return (cands[0][0], cands[0][1]), ''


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
        stance_check=True, use_pin=True):
    log = node.get_logger()
    ball_detector.setup(node)
    goal.setup(node)
    if driver is not None:
        course.TEST_ROOM_DRIVER = driver
    frame = course.world_frame()
    if given_target is not None:
        target = given_target
    else:
        target = course.target_position(None if course.USE_MAP else goal.world_pose(node, frame))
    exclude = []
    if use_pin:
        pin = locate_pin(node, target, frame)
        exclude = [ball_detector.pin_exclusion(pin[0], pin[1], course.TARGET_SHAPE)]
    ball, why = find_ball(node, frame, given_ball, exclude)
    if ball is None:
        log.error(f'Not driving: {why}')
        return False
    pose = shot.shot_pose(ball, target)
    log.info(f'Ball ({ball[0]:.2f}, {ball[1]:.2f}), target ({target[0]:.2f}, {target[1]:.2f}) in {frame}; '
             f'shot pose ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.1f} deg), '
             f'driving with {"Nav2" if course.uses_nav2() else "odometry"}')
    rec = GameRecord('approach')
    rec.stroke(ball=ball, given_ball=given_ball, target=target, shot_pose=pose,
               staging=shot.staging_pose(pose), driver='nav2' if course.uses_nav2() else 'odom_drive')

    grid = None
    if stance_check:
        grid = ball_search.obstacle_grid(node, frame)
        st = feasibility.stance(grid, ball, math.atan2(target[1] - ball[1], target[0] - ball[0]))
        rec.update(stance_ok=st.ok, stance_problems=st.problems)
        if not st.ok:
            for p in st.problems:
                log.error(f'Stance: {p}')
            log.error('Not driving: this straight shot can\'t be played from here (G3 would pick '
                      'another direction); move the ball or the obstacle, or --no-stance-check')
            rec.finish(result='bad stance', problems=st.problems)
            return False
        log.info('Stance: ok (room for the base, nothing in the swing arc)')
    ok, why = shot.drive_to_staging(node, ball, pose, grid)
    rec.event('staging', ok=ok, reason=why, pose=goal.world_pose(node, frame))
    if not ok:
        log.error(f'Staging failed: {why}')
        rec.finish(result='staging failed', reason=why)
        return False

    r = approach.align(node, pose[2], frame, ball, blind=blind, exclude=exclude)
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
        problems = preswing.check(r, club.CLUB, *_scan(node), swing.BACKSWING_YAW, swing.IMPACT_YAW)
        for p in problems:
            log.warn(f'pre-swing check: {p}')
        log.info('pre-swing check: ' + ('ok' if not problems else f'{len(problems)} problem(s)'))
    if do_show:
        show(node, r)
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
             not a.no_stance_check, not a.no_pin)
