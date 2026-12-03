"""The full shot: find the ball, line up beside it facing the target, swing.

    play_hole(node)     node is a running HelloNode; returns True if it swung

scripts/play.py runs this on the robot. config/course.yaml use_map picks the
mode: true = map frame, localization check, Nav2; false (test mode) = odom
frame, target measured from the start pose, driven on wheel odometry.
"""
import math
import time

from mini_golf.game import course, shot
from mini_golf.manipulation import startup, swing
from mini_golf.navigation import goal, localization
from mini_golf.perception import ball_detector, ball_search


def play_hole(node):
    log = node.get_logger()
    goal.setup(node)
    frame = course.world_frame()            # every position below is in this frame
    ball_detector.FLOOR_FRAME = frame
    if course.USE_MAP:
        # With a wrong pose the robot drives confidently to the wrong place.
        # Check first (scripts/check_localization.py).
        ok, report = localization.check(node, lambda: time.sleep(0.1))
        for line in report:
            log.info(f'localization: {line}')
        if not ok:
            log.error('Not localized: set "2D Pose Estimate" in RViz again, check with '
                      'scripts/check_localization.py, then rerun')
            return False
        target = course.target_position()
    else:
        # Test mode (course.yaml use_map: false): no map, the target is measured
        # from where the robot starts.
        target = course.target_position(goal.world_pose(node, frame))
        log.info(f'test mode: target at ({target[0]:.2f}, {target[1]:.2f}) in odom, '
                 f'{course.TARGET_FROM_START} (ahead, left) of the start pose')
    ball_detector.setup(node)

    startup.run(node)       # home, stow, claw open/close, arm up, gripper to the front

    # 1. Detection
    ball = ball_search.scan_for_ball(node)   # sweeps the head (and base) until it sees the ball
    ball_detector.save_debug_images(node)    # head is still pointed at the ball (or the last view)
    log.info(f'Detection result: ball = {ball}')
    if ball is None:
        x0, y0, a0 = goal.world_pose(node, frame)
        d = course.FALLBACK_BALL_DISTANCE
        ball = (x0 + d * math.cos(a0), y0 + d * math.sin(a0))
        log.info(f'No ball detected, assuming it is at ({ball[0]:.2f}, {ball[1]:.2f})')

    # 2. Moving
    if not shot.line_up(node, ball, target):
        log.error('Could not drive to the ball, not swinging')
        return False

    # 3. Swing
    swing.swing(node)

    (x, y, a), _ = node.get_robot_floor_pose_xya()
    log.info(f'Shot done. Now at ({x:.2f}, {y:.2f}), angle {a:.2f}')
    return True
