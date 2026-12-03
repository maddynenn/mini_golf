"""Swing: hit the ball with the club held in the Stretch's gripper.

The swing is split into stages so each one can be tuned on its own:

    get_ready()       from the tucked pose: extend the arm, turn the club to the
                      backswing side while it is still high, then lower it to
                      swing height (so it never comes down on the ball)
    backswing()       rotate the gripper back to one side (wrist yaw); get_ready()
                      already leaves it there
    downswing()       swing side to side through the ball (this is the hit)
    follow_through()  raise the club, then tuck it (arm.tuck) so the robot can drive

swing(node, check) runs them in order. check (optional) is called with the club
lowered, just before the downswing: if it returns False the swing is called off
and the club is raised and tucked without hitting.

The swing only uses joint_wrist_yaw (side to side). Wrist pitch (up/down) is
not moved.

The functions take a running HelloNode as their first argument. Test the swing
on its own with scripts/run_swing.py, with the robot already parked next to the
ball. Arm moves go through manipulation/arm.py, which keeps clear of the basket.
"""
import time

from mini_golf.manipulation import arm
from mini_golf.manipulation.arm import SETTLE_TIME, move
from mini_golf.robot_specs import (CLUB_CLEARANCE, CLUB_DROP, CLUB_REACH, GRASP_HEIGHT_ABOVE_LIFT,
                                   ARM_END_OUT_AT_NO_EXTENSION, GRASP_X)

# --- Tunables ---
ARM_EXTENSION = 0.2         # m, wrist_extension
# Lift so the bottom of the club is CLUB_CLEARANCE (1 in) above the floor:
# grasp height = clearance + club drop (16 in); grasp is 0.102 m above the lift.
# = 0.0254 + 0.4064 - 0.102 = 0.330 m. (It was 0.549, which left the club ~9.6 in up.)
LIFT_HEIGHT = CLUB_CLEARANCE + CLUB_DROP - GRASP_HEIGHT_ABOVE_LIFT
# LIFT_HEIGHT is below arm.MIN_LIFT (the basket limit for a tucked-in arm), so the
# swing allows down to this. It's only used after the arm is extended and the club
# is turned out, away from the robot. TODO: check on the robot that nothing touches.
SWING_MIN_LIFT = LIFT_HEIGHT

# Where the club head is at impact (wrist yaw 0, club straight out), in base_link:
# on the robot's right side, end of the arm (ARM_END_OUT_AT_NO_EXTENSION + ARM_EXTENSION)
# + CLUB_REACH out = 0.1441 + 0.2 + 0.6096 = 0.954 m. The ball has to be here for the
# club to hit it.
CLUB_HEAD_AT_IMPACT = (GRASP_X, -(ARM_END_OUT_AT_NO_EXTENSION + ARM_EXTENSION + CLUB_REACH))
BACKSWING_YAW = -1.57       # rad, joint_wrist_yaw at the top of the backswing
# The club is lowered to swing height already turned to the backswing side, so it
# never comes down where the ball is (wrist yaw 0 = arm.WRIST_YAW_OUT is the impact
# point, and at LIFT_HEIGHT the club's bottom is below the top of the ball).
# This low pose is the same one the old order reached (lower at yaw 0, then turn
# back). TODO (robot): check the club clears the base and basket while lowering.
LOWER_YAW = BACKSWING_YAW
IMPACT_YAW = 1.0            # rad, joint_wrist_yaw at the end of the swing (past center = follow-through)
DOWNSWING_DURATION = 0.5    # s, shorter = harder hit. The installed hello_helpers'
                            # move_to_pose() has no duration argument, so for now the
                            # downswing falls back to the default speed (see arm.move)


def get_ready(node, extend_first=True):
    """Lift to LIFT_HEIGHT and extend to ARM_EXTENSION.

    extend_first=True (the swing): start from the tucked pose (club high and
    inside; arm.tuck() gets there first if needed), extend the arm, turn the club
    to the backswing side while it is high, then lower it. startup.py passes
    False: right after stow the lift is low, over the basket, so it has to go up
    before the arm extends.
    """
    node.switch_to_position_mode()
    time.sleep(SETTLE_TIME)  # let the base settle after driving
    if extend_first:
        arm.tuck(node)                                   # no moves if already tucked
        move(node, {'wrist_extension': ARM_EXTENSION})
        move(node, {'joint_wrist_yaw': LOWER_YAW})       # club out and back, still high
        move(node, {'joint_lift': LIFT_HEIGHT}, min_lift=SWING_MIN_LIFT)
    else:
        # Straight after stow (startup.py): the arm is still over the basket, so
        # only go down to the normal basket limit here.
        move(node, {'joint_lift': LIFT_HEIGHT})
        move(node, {'wrist_extension': ARM_EXTENSION})


def backswing(node):
    move(node, {'joint_wrist_yaw': BACKSWING_YAW})


def downswing(node):
    # TODO: this is the part that needs work. The original used a plain
    # blocking move with the default speed, which is too slow to hit well.
    move(node, {'joint_wrist_yaw': IMPACT_YAW}, duration=DOWNSWING_DURATION)


def follow_through(node):
    """Raise the club first (turning the wrist back while low would sweep through
    the impact point again, where a softly hit ball may still be), then tuck."""
    move(node, {'joint_lift': arm.LIFT_TOP})
    arm.tuck(node)


def swing(node, check=None):
    """Full swing. Assumes the robot is already lined up with the ball.

    check: optional function called with the club lowered just before the
    downswing; if it returns False the club is raised and tucked without
    hitting. Returns True if it swung.
    """
    get_ready(node)
    backswing(node)
    if check is not None and not check():
        node.get_logger().warn('swing: called off before the downswing; raising and tucking the club')
        follow_through(node)
        return False
    downswing(node)
    follow_through(node)
    return True
