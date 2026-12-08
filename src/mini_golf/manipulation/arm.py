"""Arm moves that stay clear of the basket on the base, and the tucked pose.

Every arm/wrist/gripper move in startup.py and swing.py goes through move(),
which clamps the pose to the basket limits below and pauses afterwards so the
arm stops shaking before the next move.

    move(node, pose, velocity=, acceleration=)   blocking move at a given speed
    tuck(node)            club high and turned inside: the pose to drive in
    is_tucked(node)       True if the arm is in that pose (from /joint_states)
    safe_to_drive(node)   tucked, or stowed (arm all the way in); None if unknown
    joint_positions(node) {joint name: position} from the latest /joint_states
    move_and_measure(node, joint, position, ...)  move one joint and record its
                          position and velocity from /joint_states while it moves

Speeds: HelloNode.move_to_pose() takes (position, velocity, acceleration) per
joint, and the driver passes them to stretch_body (for the wrist yaw,
end_of_arm.move_by(v_r=, a_r=)). stretch_body may limit them to its own
configured maximum, so measure the speed actually reached (move_and_measure).
"""
import math
import time

from mini_golf.robot_specs import GRIPPER_TIP_ABOVE_LIFT, MONADNOCK, TUCK_MIN_TIP_HEIGHT

SETTLE_TIME = 1.0           # s, pause after each move so the arm stops shaking
WRIST_YAW_OUT = 0.0         # rad, joint_wrist_yaw straight out from the arm, away from the robot
                            # (the club is clear of the robot)

# --- Basket limits ---
# The basket on the base is in the way, so the arm can't go all the way down.
# MIN_LIFT measured on the robot: the club clears the basket while tucking with
# the gripper tip at least TUCK_MIN_TIP_HEIGHT (80 cm) up = joint_lift 0.86 m.
MIN_LIFT = TUCK_MIN_TIP_HEIGHT - GRIPPER_TIP_ABOVE_LIFT   # m, lowest joint_lift that clears the basket
MIN_WRIST_PITCH = -1.57     # rad, lowest joint_wrist_pitch at the swing height (TODO: measure)

# --- Tucked pose (club high and inside the robot; the pose to drive in) ---
# This is where startup.py has always ended (tested on the robot).
# joint_wrist_yaw directions (checked against the robot's URDF; the arm sticks out the
# robot's right side; straight out is WRIST_YAW_OUT):
LIFT_TOP = 1.05             # m, joint_lift near the top (max ~1.10)
WRIST_YAW_FRONT = 1.57      # rad, gripper toward the robot's front (3.4 = stow, all the way in)
# On the Monadnock robot (robot_specs.MONADNOCK) the wrist doesn't turn far
# enough inward at WRIST_YAW_INSIDE, so there the tuck turns this much further in.
MONADNOCK_TUCK_YAW_OFFSET = math.radians(40)   # rad
WRIST_YAW_INSIDE = (WRIST_YAW_FRONT + 1.48     # rad, another ~85 deg inward (= 3.05) so the club is inside
                    + (MONADNOCK_TUCK_YAW_OFFSET if MONADNOCK else 0.0))   # (3.57 on Monadnock)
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


def with_speed(pose, velocity=None, acceleration=None):
    """pose with each joint's goal as (position, velocity[, acceleration]), the
    form move_to_pose() takes. Unchanged if velocity is None (default speed)."""
    if velocity is None:
        return dict(pose)
    if acceleration is None:
        return {j: (p, float(velocity)) for j, p in pose.items()}
    return {j: (p, float(velocity), float(acceleration)) for j, p in pose.items()}


def move(node, pose, wait=SETTLE_TIME, velocity=None, acceleration=None, min_lift=MIN_LIFT):
    """Blocking move, then pause. velocity (rad/s or m/s) and acceleration
    (rad/s^2 or m/s^2) apply to every joint in pose; None = the driver's default."""
    pose = clamp_to_limits(node, pose, min_lift)
    goal = with_speed(pose, velocity, acceleration)
    node.get_logger().info(f'Moving: {goal}')
    node.move_to_pose(goal, blocking=True)
    time.sleep(wait)


# --- Moving one joint while recording it ---

MEASURE_RATE = 200.0        # Hz, how often /joint_states is sampled (it arrives at ~15-30 Hz)
ARRIVED_TOLERANCE = 0.05    # rad or m from the goal counts as arrived


def joint_sample(node, joint):
    """(time, position, velocity) of joint from the latest /joint_states, or None."""
    js = getattr(node, 'joint_state', None)
    if js is None or joint not in js.name:
        return None
    i = list(js.name).index(joint)
    vel = js.velocity[i] if len(js.velocity) > i else float('nan')
    return (time.time(), js.position[i], vel)


def move_and_measure(node, joint, position, velocity=None, acceleration=None,
                     timeout=5.0, min_lift=MIN_LIFT, on_pass=None):
    """Move one joint (non-blocking goal), sampling /joint_states until it is
    within ARRIVED_TOLERANCE of the goal or timeout. Returns the samples
    [(t, position, velocity), ...]. Doesn't pause afterwards. on_pass: (value,
    function): the function is called (once, no arguments) as soon as the joint
    passes value (or, if it never does, when the move ends)."""
    pose = clamp_to_limits(node, {joint: position}, min_lift)
    goal = with_speed(pose, velocity, acceleration)
    node.get_logger().info(f'Moving (measured): {goal}')
    samples = []
    node.move_to_pose(goal, blocking=False)
    deadline = time.time() + timeout
    last = None
    passed = on_pass is None

    def fire():
        try:
            on_pass[1]()
        except Exception as e:                  # never stop the move's measurement
            node.get_logger().warn(f'move_and_measure: on_pass failed ({e})')
    while time.time() < deadline:
        s = joint_sample(node, joint)
        if s is not None and s[1:] != last:          # only new readings
            if not passed and samples and (samples[-1][1] - on_pass[0]) * (s[1] - on_pass[0]) <= 0:
                passed = True
                fire()
            samples.append(s)
            last = s[1:]
            if abs(s[1] - pose[joint]) <= ARRIVED_TOLERANCE:
                break
        time.sleep(1.0 / MEASURE_RATE)
    else:
        node.get_logger().warn(f'move_and_measure: {joint} not at {pose[joint]:.2f} after '
                               f'{timeout:.0f} s')
    if not passed:
        fire()
    return samples


def motion_summary(samples, through=None):
    """From move_and_measure() samples: {'duration', 'peak_speed', 'speed_at'}.

    duration: s from the first to the last sample. peak_speed: largest |velocity|
    reported. speed_at: |velocity| interpolated where the position passes
    `through` (e.g. the impact angle), or None if it doesn't or isn't given.
    """
    if not samples:
        return {'duration': None, 'peak_speed': None, 'speed_at': None}
    vels = [abs(v) for _, _, v in samples if not math.isnan(v)]
    speed_at = None
    if through is not None:
        for (t0, p0, v0), (t1, p1, v1) in zip(samples, samples[1:]):
            if (p0 - through) * (p1 - through) <= 0 and p0 != p1:
                f = (through - p0) / (p1 - p0)
                if not (math.isnan(v0) or math.isnan(v1)):
                    speed_at = abs(v0 + f * (v1 - v0))
                else:                                # no velocity field: use the slope
                    speed_at = abs((p1 - p0) / (t1 - t0)) if t1 > t0 else None
                break
    return {'duration': samples[-1][0] - samples[0][0],
            'peak_speed': max(vels) if vels else None,
            'speed_at': speed_at}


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
    turns), then the extension, then turn the wrist in to WRIST_YAW_INSIDE in
    one rotation. (It used to stop at WRIST_YAW_FRONT on the way; that isn't
    needed: the wrist yaw has a limited range, so a single goal from anywhere
    below the front still turns in through the front, never round the back.)
    Moves already within tolerance are skipped.
    """
    def needed(name, value):
        return joints is None or name not in joints or abs(joints[name] - value) > TUCK_TOLERANCE[name]

    moves = []
    if needed('joint_lift', LIFT_TOP):
        moves.append({'joint_lift': LIFT_TOP})
    if needed('wrist_extension', TUCK_EXTENSION):
        moves.append({'wrist_extension': TUCK_EXTENSION})
    if needed('joint_wrist_yaw', WRIST_YAW_INSIDE):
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
