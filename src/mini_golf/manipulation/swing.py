"""Swing: hit the ball with the club held in the Stretch's gripper.

The swing is split into stages so each one can be tuned on its own:

    get_ready()       from the tucked pose: extend the arm, turn the club to the
                      backswing side while it is still high, then lower it to
                      swing height (so it never comes down on the ball)
    backswing()       rotate the gripper back to one side (wrist yaw); get_ready()
                      already leaves it there
    downswing()       swing side to side through the ball (this is the hit)
    follow_through()  raise the club, then tuck it (arm.tuck) so the robot can drive

swing(node, check, speed, before_downswing, after_downswing) runs them in order
and returns a SwingResult. check (optional) is called with the club lowered,
just before the downswing: if it returns False the swing is called off and the
club is raised and tucked without hitting. speed (rad/s) sets how fast the wrist
turns in the downswing, which is how hard the ball is hit; None = the driver's
default speed. before_downswing / after_downswing (optional) run right before the
downswing and right after it, while the arm is still: that is where the head is
aimed along the shot and the ball is tracked (perception/tracker.py), since a
head move while the arm moves would cut the arm move short.

The swing only uses joint_wrist_yaw (side to side). Wrist pitch (up/down) is
not moved.

The functions take a running HelloNode as their first argument. Test the swing
on its own with scripts/run_swing.py, with the robot already parked next to the
ball. Arm moves go through manipulation/arm.py, which keeps clear of the basket.
"""
import time
from collections import namedtuple

from mini_golf.manipulation import arm, club
from mini_golf.manipulation.arm import SETTLE_TIME, move
from mini_golf.robot_specs import GRIPPER_TIP_ABOVE_LIFT, SWING_TIP_HEIGHT

# --- Tunables ---
ARM_EXTENSION = 0.2         # m, wrist_extension
# Lift so the gripper tip is SWING_TIP_HEIGHT (robot_specs, 43 cm, measured with a tape in R1)
# above the floor: = 0.43 + 0.06 = 0.49 m. (It was 0.330, tip at 27 cm: the club hit the floor.)
# With the 16 in club that leaves ~2 cm under the club head (measured on the carpet in R1).
LIFT_HEIGHT = SWING_TIP_HEIGHT - GRIPPER_TIP_ABOVE_LIFT
# LIFT_HEIGHT is below arm.MIN_LIFT (the basket limit for a tucked-in arm), so the
# swing allows down to this. It's only used after the arm is extended and the club
# is turned out, away from the robot. Checked in R1: the club clears the ball, base,
# basket and floor.
SWING_MIN_LIFT = LIFT_HEIGHT

# Where the club head is at impact (wrist yaw 0, club straight out), in base_link, at
# ARM_EXTENSION: the ball has to be here for the club to hit it. From config/club.yaml
# (scripts/measure_club.py) if it exists; otherwise from the hand measurements: on the
# robot's right side, end of the arm (ARM_END_OUT_AT_NO_EXTENSION + ARM_EXTENSION)
# + CLUB_REACH out = 0.1441 + 0.2 + 0.6096 = 0.954 m. See manipulation/club.py.
CLUB_HEAD_AT_IMPACT = club.club_head_at_impact(ARM_EXTENSION)
BACKSWING_YAW = -1.57       # rad, joint_wrist_yaw at the top of the backswing
# The club is lowered to swing height already turned to the backswing side, so it
# never comes down where the ball is (wrist yaw 0 = arm.WRIST_YAW_OUT is the impact
# point, and at LIFT_HEIGHT the club's bottom is below the top of the ball).
# This low pose is the same one the old order reached (lower at yaw 0, then turn
# back). TODO (robot): check the club clears the base and basket while lowering.
LOWER_YAW = BACKSWING_YAW
IMPACT_YAW = 1.0            # rad, joint_wrist_yaw at the end of the swing (past center = follow-through)

# --- Downswing speed (how hard the ball is hit) ---
DOWNSWING_SPEED = None      # rad/s, wrist yaw speed in the downswing. None = the driver's
                            # default speed (what the swing has always used)
DOWNSWING_ACCEL = None      # rad/s^2, None = the driver's default
MAX_DOWNSWING_SPEED = 3.0   # rad/s, never ask for more. Placeholder: the Dynamixel wrist
                            # yaw's no-load top speed is ~3 rad/s and stretch_body may limit
                            # it further. TODO (robot, R1): measure with run_swing.py --speed
MIN_DOWNSWING_SPEED = 0.2   # rad/s, slower than this barely moves the ball

SwingResult = namedtuple('SwingResult', 'swung motion after')
# swung: True if the downswing happened. motion: arm.motion_summary() of the
# downswing ({'duration', 'peak_speed', 'speed_at'}, speed_at = at the impact
# angle) if it was measured, else None. after: what after_downswing returned
# (e.g. a tracker.Track), else None.


def get_ready(node, extend_first=True, extension=None):
    """Lift to LIFT_HEIGHT and extend to extension (default ARM_EXTENSION).

    extend_first=True (the swing): start from the tucked pose (club high and
    inside; arm.tuck() gets there first if needed), extend the arm, turn the club
    to the backswing side while it is high, then lower it. startup.py passes
    False: right after stow the lift is low, over the basket, so it has to go up
    before the arm extends.
    """
    extension = ARM_EXTENSION if extension is None else extension
    node.switch_to_position_mode()
    time.sleep(SETTLE_TIME)  # let the base settle after driving
    if extend_first:
        if not _tucked_but_for_extension(node):
            arm.tuck(node)                               # no moves if already tucked
        move(node, {'wrist_extension': extension})
        move(node, {'joint_wrist_yaw': LOWER_YAW})       # club out and back, still high
        move(node, {'joint_lift': LIFT_HEIGHT}, min_lift=SWING_MIN_LIFT)
    else:
        # Straight after stow (startup.py): the arm is still over the basket, so
        # only go down to the normal basket limit here.
        move(node, {'joint_lift': LIFT_HEIGHT})
        move(node, {'wrist_extension': ARM_EXTENSION})


def _tucked_but_for_extension(node):
    """True if the arm is tucked apart from the extension (N4 sets the extension
    with the club tucked: no need to pull it back in first)."""
    j = arm.joint_positions(node)
    if j is None or 'wrist_extension' not in j:
        return False
    return arm.is_tucked_pose(dict(j, wrist_extension=arm.TUCK_EXTENSION))


def backswing(node):
    move(node, {'joint_wrist_yaw': BACKSWING_YAW})


def clamp_speed(node, speed):
    """speed limited to MIN/MAX_DOWNSWING_SPEED (None stays None)."""
    if speed is None:
        return None
    clamped = min(max(float(speed), MIN_DOWNSWING_SPEED), MAX_DOWNSWING_SPEED)
    if clamped != speed:
        node.get_logger().warn(f'downswing: speed {speed:.2f} rad/s limited to {clamped:.2f}')
    return clamped


def downswing(node, speed=DOWNSWING_SPEED, acceleration=DOWNSWING_ACCEL, measure=False,
              at_impact=None):
    """Swing the wrist from the backswing through the ball to IMPACT_YAW.

    speed (rad/s) and acceleration (rad/s^2): None = the driver's default.
    measure=True records the wrist's motion from /joint_states and returns
    arm.motion_summary() (speed_at = speed at the impact angle); else None.
    at_impact: called (no arguments) when the wrist passes the ball
    (arm.WRIST_YAW_OUT; measure=True), or just before the move otherwise.
    """
    speed = clamp_speed(node, speed)
    pose = {'joint_wrist_yaw': IMPACT_YAW}
    if not measure:
        if at_impact is not None:
            at_impact()
        move(node, pose, velocity=speed, acceleration=acceleration, min_lift=SWING_MIN_LIFT)
        return None
    samples = arm.move_and_measure(node, 'joint_wrist_yaw', IMPACT_YAW, velocity=speed,
                                   acceleration=acceleration, min_lift=SWING_MIN_LIFT,
                                   on_pass=None if at_impact is None else (arm.WRIST_YAW_OUT, at_impact))
    time.sleep(SETTLE_TIME)
    motion = arm.motion_summary(samples, through=arm.WRIST_YAW_OUT)
    fmt = lambda v, unit: 'n/a' if v is None else f'{v:.2f} {unit}'   # noqa: E731
    node.get_logger().info(
        f'downswing: asked {fmt(speed, "rad/s") if speed else "default speed"}; '
        f'measured peak {fmt(motion["peak_speed"], "rad/s")}, at impact '
        f'{fmt(motion["speed_at"], "rad/s")}, took {fmt(motion["duration"], "s")} '
        f'({len(samples)} joint_states samples)')
    return motion


def follow_through(node):
    """Raise the club first (turning the wrist back while low would sweep through
    the impact point again, where a softly hit ball may still be), then tuck."""
    move(node, {'joint_lift': arm.LIFT_TOP})
    arm.tuck(node)


def swing(node, check=None, speed=DOWNSWING_SPEED, acceleration=DOWNSWING_ACCEL, measure=False,
          before_downswing=None, after_downswing=None, extension=None, at_impact=None):
    """Full swing. Assumes the robot is already lined up with the ball.

    check: optional function called with the club lowered just before the
    downswing; if it returns False the club is raised and tucked without
    hitting. speed / acceleration / measure: see downswing().
    before_downswing / after_downswing: optional functions (no arguments) run
    just before and just after the downswing, while the arm is still.
    extension: the arm extension to swing at (default ARM_EXTENSION; N4 picks one
    to reach the ball). at_impact: see downswing() (e.g. start tracking there).
    Returns a SwingResult (swung, motion, after).
    """
    get_ready(node, extension=extension)
    backswing(node)
    if check is not None and not check():
        node.get_logger().warn('swing: called off before the downswing; raising and tucking the club')
        follow_through(node)
        return SwingResult(False, None, None)
    if before_downswing is not None:
        before_downswing()
    motion = downswing(node, speed, acceleration, measure, at_impact)
    after = after_downswing() if after_downswing is not None else None
    follow_through(node)
    return SwingResult(True, motion, after)
