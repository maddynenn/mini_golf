"""Swing: hit the ball with the club held in the Stretch's gripper.

The swing is split into stages so each one can be tuned on its own:

    get_ready()       extend the arm, rotate the club out, then lower to swing height
    backswing()       rotate the gripper back to one side (wrist yaw)
    downswing()       swing side to side through the ball (this is the hit)
    follow_through()  bring the wrist back to a safe pose

The swing only uses joint_wrist_yaw (side to side). Wrist pitch (up/down) is
not moved.

The functions take a running HelloNode as their first argument. Test the swing
on its own with scripts/run_swing.py, with the robot already parked next to the
ball. Arm moves go through manipulation/arm.py, which keeps clear of the basket.
"""
import time

from mini_golf.manipulation.arm import SETTLE_TIME, WRIST_YAW_OUT, move

# --- Tunables ---
HOME_LIFT = 0.6             # m, joint_lift home height
INCH = 0.0254               # m
LIFT_HEIGHT = HOME_LIFT - 2 * INCH  # m, 2 in below home = 0.5492
ARM_EXTENSION = 0.2         # m, wrist_extension
BACKSWING_YAW = -1.57       # rad, joint_wrist_yaw at the top of the backswing
IMPACT_YAW = 1.0            # rad, joint_wrist_yaw at the end of the swing (past center = follow-through)
DOWNSWING_DURATION = 0.5    # s, shorter = harder hit. The installed hello_helpers'
                            # move_to_pose() has no duration argument, so for now the
                            # downswing falls back to the default speed (see arm.move)


def get_ready(node, extend_first=True):
    """Lift to LIFT_HEIGHT and extend to ARM_EXTENSION.

    extend_first=True (the swing): the arm comes in high from startup with the
    club tucked inside, so go out first (extend the arm, rotate the club out),
    then down. startup.py passes False: right after stow the lift is low, over
    the basket, so it has to go up before the arm extends.
    """
    node.switch_to_position_mode()
    time.sleep(SETTLE_TIME)  # let the base settle after driving
    if extend_first:
        move(node, {'wrist_extension': ARM_EXTENSION})
        move(node, {'joint_wrist_yaw': WRIST_YAW_OUT})   # club out from inside the robot
        move(node, {'joint_lift': LIFT_HEIGHT})
    else:
        move(node, {'joint_lift': LIFT_HEIGHT})
        move(node, {'wrist_extension': ARM_EXTENSION})


def backswing(node):
    move(node, {'joint_wrist_yaw': BACKSWING_YAW})


def downswing(node):
    # TODO: this is the part that needs work. The original used a plain
    # blocking move with the default speed, which is too slow to hit well.
    move(node, {'joint_wrist_yaw': IMPACT_YAW}, duration=DOWNSWING_DURATION)


def follow_through(node):
    # Center the wrist before anything else moves.
    move(node, {'joint_wrist_yaw': 0.0})
    # TODO: stow the robot here if lining up the next shot needs the arm out of the way


def swing(node):
    """Full swing. Assumes the robot is already lined up with the ball."""
    get_ready(node)
    backswing(node)
    downswing(node)
    follow_through(node)
