"""The full shot: find the ball, line up behind it facing the hole, swing.

    play_hole(node)     node is a running HelloNode; returns True if it swung

scripts/play.py runs this on the robot.
"""
import math

from mini_golf.game import course, shot
from mini_golf.manipulation import startup, swing
from mini_golf.navigation import goal
from mini_golf.perception import ball_detector, ball_search


def play_hole(node):
    log = node.get_logger()
    ball_detector.setup(node)
    goal.setup(node)

    startup.run(node)       # home, stow, claw open/close, arm up, gripper to the front

    # 1. Detection
    ball = ball_search.scan_for_ball(node)   # sweeps the head (and base) until it sees the ball
    ball_detector.save_debug_images(node)    # head is still pointed at the ball (or the last view)
    log.info(f'Detection result: ball = {ball}')
    hole = course.HOLE
    if ball is None:
        x0, y0, a0 = goal.map_pose(node)
        d = course.FALLBACK_BALL_DISTANCE
        ball = (x0 + d * math.cos(a0), y0 + d * math.sin(a0))
        log.info(f'No ball detected, assuming it is at ({ball[0]:.2f}, {ball[1]:.2f})')

    # 2. Moving
    if not shot.line_up_with_ball(node, ball, hole):
        log.error('Could not drive to the ball, not swinging')
        return False

    # 3. Swing
    swing.swing(node)

    (x, y, a), _ = node.get_robot_floor_pose_xya()
    log.info(f'Shot done. Now at ({x:.2f}, {y:.2f}), angle {a:.2f}')
    return True
