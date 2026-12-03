"""Startup: get the robot and club ready before looking for the ball.

    home -> stow -> initial swing position -> gripper outward -> open the claw
    for 2 s -> close it -> tuck (arm.tuck: raise the arm to the top, gripper to
    the front, then another ~85 deg inward so the club is inside)

game/play.py calls run(node). Test it on its own with scripts/run_startup.py
(only the driver needs to be running).
"""
from mini_golf.manipulation import arm, swing
from mini_golf.manipulation.arm import WRIST_YAW_OUT, move

GRIPPER_OPEN = 0.4        # rad, joint_gripper_finger_left (bigger = wider; ~0.6 is fully open)
GRIPPER_CLOSED = 0.0      # rad, fingers together without squeezing (negative squeezes)
GRIPPER_OPEN_TIME = 2.0   # s to hold the claw open
# The pose startup ends in (club high and inside) is arm.tuck(); its joint
# values (LIFT_TOP, WRIST_YAW_FRONT, WRIST_YAW_INSIDE) are in arm.py.


def startup_routine(node):
    """Initial swing position, gripper outward, open the claw 2 s, close it, then
    tuck (raise the arm, rotate the gripper to the front, then another ~85 deg inward)."""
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


def run(node):
    """Home, stow, then the startup routine."""
    node.get_logger().info('Startup: homing (re-homes every joint, ~30 s)')
    node.home_the_robot()
    node.get_logger().info('Startup: stowing')
    node.stow_the_robot()
    startup_routine(node)
    node.get_logger().info('Startup: done')
