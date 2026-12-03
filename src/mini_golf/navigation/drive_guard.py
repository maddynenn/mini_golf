"""Never drive with the club out.

Nav2 and the costmaps only know the base's footprint, so a club sticking out
0.95 m to the robot's right side can hit things. Every base move (goal.go_to,
odom_drive.go_to, base.turn_in_place) calls require_safe_arm() first:

    if not drive_guard.require_safe_arm(node):
        return False                     # not driving

Tucked (arm.tuck) or stowed (stretch_robot_stow.py) both count as safe. If the
arm is in any other pose it is tucked first. If /joint_states hasn't arrived,
the arm's pose is unknown and the robot doesn't drive.
"""
import time

from mini_golf.manipulation import arm

JOINT_STATES_WAIT = 2.0     # s to wait for the first /joint_states


def require_safe_arm(node, wait=JOINT_STATES_WAIT):
    """Make sure the arm is tucked or stowed. Returns True if it's safe to drive."""
    log = node.get_logger()
    deadline = time.time() + wait
    state = arm.safe_to_drive(node)
    while state is None and time.time() < deadline:
        time.sleep(0.05)
        state = arm.safe_to_drive(node)
    if state is None:
        log.error('drive guard: no /joint_states, so the arm pose is unknown: not driving')
        return False
    if state:
        return True
    log.warn('drive guard: the club is not tucked: tucking it before driving')
    arm.tuck(node)
    if arm.safe_to_drive(node):
        return True
    log.error(f'drive guard: still not tucked after tucking ({arm.joint_positions(node)}): '
              'not driving')
    return False
