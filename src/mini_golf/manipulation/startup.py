"""Startup: get the robot and club ready before looking for the ball.

    home -> stow -> initial swing position -> gripper outward -> open the claw
    for 2 s -> close it -> tuck (arm.tuck: raise the arm to the top, then turn
    the gripper in past the front, ~175 deg from straight out, so the club is inside)

game/play.py calls run(node) with --startup. Test it on its own with scripts/run_startup.py
(only the driver needs to be running).

hand_over_club(node) is for giving the robot the club (scripts/give_club.py):
raise to the tuck height, gripper outward, open the claw for 3 s, close it, tuck.
"""
import math

from mini_golf.manipulation import arm, swing
from mini_golf.manipulation.arm import WRIST_YAW_OUT, move
from mini_golf.robot_specs import MONADNOCK

GRIPPER_OPEN = 0.4        # rad, joint_gripper_finger_left (bigger = wider; ~0.6 is fully open)
# On the Monadnock robot (robot_specs.MONADNOCK):
# - the wrist turns too far in hand_over_club() before the claw opens, so there
#   it stops this much short of WRIST_YAW_OUT (on the side it comes from: the
#   tuck is at positive yaw)
# - the claw doesn't close tightly enough on the club, so it closes this much
#   further (negative = squeeze harder)
# (Its tuck offset, MONADNOCK_TUCK_YAW_OFFSET, is in arm.py.)
MONADNOCK_YAW_OFFSET = math.radians(40)   # rad
MONADNOCK_CLOSE_OFFSET = -0.1             # rad
GRIPPER_CLOSED = (0.0     # rad, fingers together without squeezing (negative squeezes)
                  + (MONADNOCK_CLOSE_OFFSET if MONADNOCK else 0.0))
HAND_OVER_WRIST_YAW = WRIST_YAW_OUT + (MONADNOCK_YAW_OFFSET if MONADNOCK else 0.0)   # rad
GRIPPER_OPEN_TIME = 2.0   # s to hold the claw open
HAND_OVER_TIME = 3.0      # s the claw stays open in hand_over_club(), to put the club in
# The pose startup ends in (club high and inside) is arm.tuck(); its joint
# values (LIFT_TOP, WRIST_YAW_FRONT, WRIST_YAW_INSIDE) are in arm.py.


def startup_routine(node):
    """Initial swing position, gripper outward, open the claw 2 s, close it, then
    tuck (raise the arm, then rotate the gripper inside in one turn)."""
    log = node.get_logger()
    log.info('Startup: going to the initial swing position')
    swing.get_ready(node, extend_first=False)   # just stowed (lift low): lift first, then extend

    # Stow leaves the gripper tucked in, where the robot blocks the club: face it out first.
    log.info('Startup: turning the gripper outward')
    move(node, {'joint_wrist_yaw': WRIST_YAW_OUT})

    log.info(f'Startup: opening the claw for {GRIPPER_OPEN_TIME:.0f} s')
    move(node, {'joint_gripper_finger_left': GRIPPER_OPEN}, wait=GRIPPER_OPEN_TIME)
    log.info('Startup: closing the claw')
    move(node, {'joint_gripper_finger_left': GRIPPER_CLOSED})

    log.info('Startup: raising the arm and turning the club inside (tuck)')
    arm.tuck(node)


def hand_over_club(node, open_time=HAND_OVER_TIME):
    """Take the club from a person: raise the arm to the tuck height
    (arm.LIFT_TOP), turn the gripper outward (the robot blocks it when it faces
    in), open the claw for open_time s, close it on the club, then tuck.
    On the Monadnock robot (robot_specs.MONADNOCK) the wrist turns less
    (HAND_OVER_WRIST_YAW), the claw closes tighter and the tuck goes further in."""
    log = node.get_logger()
    node.switch_to_position_mode()
    log.info('Give club: raising the arm to the tuck height')
    move(node, {'joint_lift': arm.LIFT_TOP})
    log.info(f'Give club: turning the gripper outward (wrist yaw {HAND_OVER_WRIST_YAW:.2f} rad'
             f'{", Monadnock" if MONADNOCK else ""})')
    move(node, {'joint_wrist_yaw': HAND_OVER_WRIST_YAW})
    log.info(f'Give club: opening the claw; put the club in within {open_time:.0f} s')
    move(node, {'joint_gripper_finger_left': GRIPPER_OPEN}, wait=open_time)
    log.info(f'Give club: closing the claw ({GRIPPER_CLOSED:.2f} rad)')
    move(node, {'joint_gripper_finger_left': GRIPPER_CLOSED})
    log.info(f'Give club: tucking the club (wrist yaw {arm.WRIST_YAW_INSIDE:.2f} rad)')
    arm.tuck(node)
    return arm.is_tucked(node)


def run(node):
    """Home, stow, then the startup routine."""
    node.get_logger().info('Startup: homing (re-homes every joint, ~30 s)')
    node.home_the_robot()
    node.get_logger().info('Startup: stowing')
    node.stow_the_robot()
    startup_routine(node)
    node.get_logger().info('Startup: done')
