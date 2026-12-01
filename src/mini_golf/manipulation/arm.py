"""Arm moves that stay clear of the basket on the base.

Every arm/wrist/gripper move in startup.py and swing.py goes through move(),
which clamps the pose to the basket limits below and pauses afterwards so the
arm stops shaking before the next move.
"""
import time

SETTLE_TIME = 1.0           # s, pause after each move so the arm stops shaking
WRIST_YAW_OUT = 0.0         # rad, joint_wrist_yaw straight out from the arm, away from the robot
                            # (the club is clear of the robot)

# --- Basket limits ---
# The basket on the base is in the way, so the arm can't go all the way down.
# Placeholders: find the real values on the robot by lowering slowly
# (stretch_xbox_controller / small steps) and noting where it gets close.
MIN_LIFT = 0.4              # m, lowest joint_lift that clears the basket (TODO: measure)
MIN_WRIST_PITCH = -1.57     # rad, lowest joint_wrist_pitch at the swing height (TODO: measure)


def clamp_to_limits(node, pose, min_lift=MIN_LIFT):
    """Keep the arm out of the basket. Logs a warning if anything gets clamped.

    min_lift: the lowest joint_lift allowed. The swing passes a lower value,
    since by then the arm is extended and the club points away from the robot.
    """
    safe = dict(pose)
    if 'joint_lift' in safe and safe['joint_lift'] < min_lift:
        safe['joint_lift'] = min_lift
    if 'joint_wrist_pitch' in safe and safe['joint_wrist_pitch'] < MIN_WRIST_PITCH:
        safe['joint_wrist_pitch'] = MIN_WRIST_PITCH
    if safe != pose:
        node.get_logger().warn(f'Clamped {pose} -> {safe} to avoid the basket')
    return safe


def move(node, pose, wait=SETTLE_TIME, duration=None, min_lift=MIN_LIFT):
    """Blocking move, then pause. duration speeds up/slows down the move if supported."""
    pose = clamp_to_limits(node, pose, min_lift)
    node.get_logger().info(f'Moving: {pose}')
    if duration is None:
        node.move_to_pose(pose, blocking=True)
    else:
        try:
            node.move_to_pose(pose, blocking=True, duration=duration)
        except TypeError:
            node.get_logger().warn('move_to_pose has no duration arg; using default speed')
            node.move_to_pose(pose, blocking=True)
    time.sleep(wait)
