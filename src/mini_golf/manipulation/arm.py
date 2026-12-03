"""Arm moves that stay clear of the basket on the base, and the tucked pose.

Every arm/wrist/gripper move in startup.py and swing.py goes through move(),
which clamps the pose to the basket limits below and pauses afterwards so the
arm stops shaking before the next move.

    tuck(node)            club high and turned inside: the pose to drive in
    is_tucked(node)       True if the arm is in that pose (from /joint_states)
    safe_to_drive(node)   tucked, or stowed (arm all the way in); None if unknown
    joint_positions(node) {joint name: position} from the latest /joint_states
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

# --- Tucked pose (club high and inside the robot; the pose to drive in) ---
# This is where startup.py has always ended (tested on the robot).
# joint_wrist_yaw directions (checked against the robot's URDF; the arm sticks out the
# robot's right side; straight out is WRIST_YAW_OUT):
LIFT_TOP = 1.05             # m, joint_lift near the top (max ~1.10)
WRIST_YAW_FRONT = 1.57      # rad, gripper toward the robot's front (3.4 = stow, all the way in)
WRIST_YAW_INSIDE = WRIST_YAW_FRONT + 1.48   # rad, another ~85 deg inward (= 3.05) so the club is inside
TUCK_EXTENSION = 0.2        # m, wrist_extension (same as swing.ARM_EXTENSION). The arm end is
                            # then ~7 cm outside the base footprint (radius 0.27 m).
                            # TODO (robot): check whether retracting further hits the mast with
                            # the club inside; if not, use a smaller value
TUCK_TOLERANCE = {'joint_lift': 0.05, 'wrist_extension': 0.03, 'joint_wrist_yaw': 0.15}

# Stowed (stretch_robot_stow.py / stow_the_robot()): arm all the way in, wrist turned in.
STOWED_MAX_EXTENSION = 0.03  # m
STOWED_MIN_WRIST_YAW = 3.0   # rad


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


# --- Reading the arm's pose ---

def joint_positions(node):
    """{joint name: position} from the latest /joint_states, or None if none yet."""
    js = getattr(node, 'joint_state', None)
    if js is None or not js.name:
        return None
    return dict(zip(js.name, js.position))


def is_tucked_pose(joints):
    """True if joints (a joint_positions() dict) are within TUCK_TOLERANCE of the tuck pose."""
    target = {'joint_lift': LIFT_TOP, 'wrist_extension': TUCK_EXTENSION,
              'joint_wrist_yaw': WRIST_YAW_INSIDE}
    return all(name in joints and abs(joints[name] - value) <= TUCK_TOLERANCE[name]
               for name, value in target.items())


def is_stowed_pose(joints):
    """True if joints show the arm all the way in with the wrist turned in (stowed)."""
    return ('wrist_extension' in joints and 'joint_wrist_yaw' in joints
            and joints['wrist_extension'] <= STOWED_MAX_EXTENSION
            and joints['joint_wrist_yaw'] >= STOWED_MIN_WRIST_YAW)


def is_tucked(node):
    joints = joint_positions(node)
    return joints is not None and is_tucked_pose(joints)


def safe_to_drive(node):
    """True if the arm is tucked or stowed, False if not, None if /joint_states
    hasn't arrived (unknown)."""
    joints = joint_positions(node)
    if joints is None:
        return None
    return is_tucked_pose(joints) or is_stowed_pose(joints)


# --- Tucking ---

def tuck_moves(joints):
    """The moves (in order) that take the arm from joints to the tuck pose.

    joints: a joint_positions() dict, or None if unknown (then every move is
    made). Order: lift to the top first (so a low club rises before anything
    turns), then the extension, then turn the wrist in through the front, as
    startup has always done. Moves already within tolerance are skipped.
    """
    def needed(name, value):
        return joints is None or name not in joints or abs(joints[name] - value) > TUCK_TOLERANCE[name]

    moves = []
    if needed('joint_lift', LIFT_TOP):
        moves.append({'joint_lift': LIFT_TOP})
    if needed('wrist_extension', TUCK_EXTENSION):
        moves.append({'wrist_extension': TUCK_EXTENSION})
    if needed('joint_wrist_yaw', WRIST_YAW_INSIDE):
        yaw = None if joints is None else joints.get('joint_wrist_yaw')
        if yaw is None or yaw < WRIST_YAW_FRONT - TUCK_TOLERANCE['joint_wrist_yaw']:
            moves.append({'joint_wrist_yaw': WRIST_YAW_FRONT})   # through the front, not the back
        moves.append({'joint_wrist_yaw': WRIST_YAW_INSIDE})
    return moves


def tuck(node):
    """Raise the club and turn it inside the robot (the pose to drive in)."""
    log = node.get_logger()
    moves = tuck_moves(joint_positions(node))
    if not moves:
        log.info('tuck: already tucked')
        return
    node.switch_to_position_mode()
    log.info('tuck: raising the club and turning it inside')
    for pose in moves:
        move(node, pose)
