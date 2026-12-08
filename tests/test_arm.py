"""Tests for the tucked pose, the swing's move order and the drive guard (M2)."""
import pytest

from fake_arm import STOWED, FakeArmNode

arm = pytest.importorskip('mini_golf.manipulation.arm')
swing = pytest.importorskip('mini_golf.manipulation.swing')
startup = pytest.importorskip('mini_golf.manipulation.startup')
drive_guard = pytest.importorskip('mini_golf.navigation.drive_guard')

TUCKED = {'joint_lift': arm.LIFT_TOP, 'wrist_extension': arm.TUCK_EXTENSION,
          'joint_wrist_yaw': arm.WRIST_YAW_INSIDE, 'joint_gripper_finger_left': 0.0}
AFTER_SWING = {'joint_lift': swing.LIFT_HEIGHT, 'wrist_extension': swing.ARM_EXTENSION,
               'joint_wrist_yaw': swing.IMPACT_YAW, 'joint_gripper_finger_left': 0.0}


@pytest.fixture(autouse=True)
def no_sleep(monkeypatch):
    for module in (arm, swing, drive_guard):
        monkeypatch.setattr(module.time, 'sleep', lambda s: None)


# --- reading the pose ---

def test_tucked_and_stowed_poses():
    assert arm.is_tucked_pose(TUCKED) and not arm.is_stowed_pose(TUCKED)
    assert arm.is_stowed_pose(STOWED) and not arm.is_tucked_pose(STOWED)
    assert not arm.is_tucked_pose(AFTER_SWING) and not arm.is_stowed_pose(AFTER_SWING)


def test_safe_to_drive():
    assert arm.safe_to_drive(FakeArmNode(TUCKED)) is True
    assert arm.safe_to_drive(FakeArmNode(STOWED)) is True
    assert arm.safe_to_drive(FakeArmNode(AFTER_SWING)) is False
    assert arm.safe_to_drive(FakeArmNode(publish_joint_states=False)) is None


# --- tucking ---

def test_tuck_from_after_the_swing_raises_first_then_turns_in_through_the_front():
    assert arm.tuck_moves(AFTER_SWING) == [
        {'joint_lift': arm.LIFT_TOP},
        {'joint_wrist_yaw': arm.WRIST_YAW_FRONT},
        {'joint_wrist_yaw': arm.WRIST_YAW_INSIDE}]


def test_tuck_from_stowed_raises_extends_then_turns_in():
    # stow's wrist yaw (3.4) is already past the front, so it goes straight to inside
    assert arm.tuck_moves(STOWED) == [
        {'joint_lift': arm.LIFT_TOP},
        {'wrist_extension': arm.TUCK_EXTENSION},
        {'joint_wrist_yaw': arm.WRIST_YAW_INSIDE}]


def test_tuck_when_already_tucked_does_nothing():
    node = FakeArmNode(TUCKED)
    arm.tuck(node)
    assert node.moves == []


def test_tuck_with_unknown_pose_makes_every_move():
    moves = arm.tuck_moves(None)
    assert moves[0] == {'joint_lift': arm.LIFT_TOP}
    assert moves[-1] == {'joint_wrist_yaw': arm.WRIST_YAW_INSIDE}
    assert len(moves) == 4


# --- startup still makes the same moves as before M2 ---

def test_startup_routine_moves_unchanged():
    node = FakeArmNode(STOWED)
    startup.startup_routine(node)
    assert node.moves == [
        {'joint_lift': arm.MIN_LIFT},                  # LIFT_HEIGHT, clamped over the basket
        {'wrist_extension': swing.ARM_EXTENSION},
        {'joint_wrist_yaw': arm.WRIST_YAW_OUT},
        {'joint_gripper_finger_left': startup.GRIPPER_OPEN},
        {'joint_gripper_finger_left': startup.GRIPPER_CLOSED},
        {'joint_lift': arm.LIFT_TOP},
        {'joint_wrist_yaw': arm.WRIST_YAW_FRONT},
        {'joint_wrist_yaw': arm.WRIST_YAW_INSIDE}]
    assert arm.is_tucked(node)


# --- the swing never lowers the club onto the ball ---

def low(joints):
    return joints['joint_lift'] < arm.MIN_LIFT


def near_impact(joints, margin=0.5):
    return abs(joints['joint_wrist_yaw'] - arm.WRIST_YAW_OUT) < margin


@pytest.mark.parametrize('start', [TUCKED, STOWED, AFTER_SWING])
def test_swing_order_is_safe(start):
    node = FakeArmNode(start)
    assert swing.swing(node).swung is True
    downswing = next(i for i, m in enumerate(node.moves)
                     if m.get('joint_wrist_yaw') == swing.IMPACT_YAW
                     and node.history[i - 1]['joint_lift'] == swing.LIFT_HEIGHT)
    before = node.history[:downswing]
    # Before the downswing the club is never low while near the impact point...
    assert not any(low(j) and near_impact(j) for j in before)
    # ...and it was low only at the backswing side.
    lowered = [j for j in before if low(j)]
    assert lowered and all(j['joint_wrist_yaw'] == swing.LOWER_YAW for j in lowered)
    # After the hit, the first move raises the club before the wrist turns.
    assert node.moves[downswing + 1] == {'joint_lift': arm.LIFT_TOP}
    assert arm.is_tucked(node)


def test_swing_called_off_by_the_check_does_not_hit():
    node = FakeArmNode(TUCKED)
    checked = []

    def check():
        checked.append(dict(node.joints))
        return False

    assert swing.swing(node, check=check).swung is False
    assert checked and checked[0]['joint_lift'] == swing.LIFT_HEIGHT       # club was lowered
    assert all(m.get('joint_wrist_yaw') != swing.IMPACT_YAW for m in node.moves)
    assert arm.is_tucked(node)


# --- the drive guard ---

def test_guard_lets_a_tucked_or_stowed_arm_drive_without_moving():
    for joints in (TUCKED, STOWED):
        node = FakeArmNode(joints)
        assert drive_guard.require_safe_arm(node) is True
        assert node.moves == []


def test_guard_tucks_a_club_that_is_out():
    node = FakeArmNode(AFTER_SWING)
    assert drive_guard.require_safe_arm(node) is True
    assert node.moves[0] == {'joint_lift': arm.LIFT_TOP}
    assert arm.is_tucked(node)


def test_guard_refuses_when_the_arm_pose_is_unknown():
    node = FakeArmNode(publish_joint_states=False)
    assert drive_guard.require_safe_arm(node, wait=0.0) is False
    assert node.moves == []


def test_go_to_does_not_drive_when_the_guard_refuses(monkeypatch):
    goal = pytest.importorskip('mini_golf.navigation.goal')
    monkeypatch.setattr(goal.drive_guard, 'require_safe_arm', lambda node: False)
    monkeypatch.setattr(goal, 'nav2_go_to', lambda *a: pytest.fail('drove anyway'))
    node = FakeArmNode(AFTER_SWING)
    assert goal.go_to(node, 1.0, 2.0, 0.0) is False
    assert 'navigation' not in node.modes


# --- swing speed (M1) ---

def test_move_without_speed_sends_plain_positions():
    node = FakeArmNode(TUCKED)
    arm.move(node, {'joint_wrist_yaw': 1.0})
    assert node.goals == [{'joint_wrist_yaw': 1.0}]


def test_move_with_speed_sends_position_velocity_acceleration():
    node = FakeArmNode(TUCKED)
    arm.move(node, {'joint_wrist_yaw': 1.0}, velocity=2.0)
    arm.move(node, {'joint_wrist_yaw': 0.5}, velocity=2.0, acceleration=8.0)
    assert node.goals == [{'joint_wrist_yaw': (1.0, 2.0)}, {'joint_wrist_yaw': (0.5, 2.0, 8.0)}]


def test_move_with_speed_still_clamps_to_the_basket():
    node = FakeArmNode(TUCKED)
    arm.move(node, {'joint_lift': 0.1}, velocity=0.1)
    assert node.goals == [{'joint_lift': (arm.MIN_LIFT, 0.1)}]


def test_downswing_speed_is_sent_and_limited():
    node = FakeArmNode(TUCKED)
    swing.downswing(node, speed=2.0)
    swing.downswing(node, speed=99.0)
    swing.downswing(node, speed=0.0)
    swing.downswing(node)                              # default: no velocity field
    assert [g['joint_wrist_yaw'] for g in node.goals] == [
        (swing.IMPACT_YAW, 2.0), (swing.IMPACT_YAW, swing.MAX_DOWNSWING_SPEED),
        (swing.IMPACT_YAW, swing.MIN_DOWNSWING_SPEED), swing.IMPACT_YAW]


def test_swing_passes_the_speed_to_the_downswing_only():
    node = FakeArmNode(TUCKED)
    result = swing.swing(node, speed=1.5)
    with_speed = [g for g in node.goals if isinstance(g.get('joint_wrist_yaw'), tuple)]
    assert with_speed == [{'joint_wrist_yaw': (swing.IMPACT_YAW, 1.5)}]
    assert result.swung and result.motion is None       # not measured


def test_measured_swing_returns_a_motion_summary():
    node = FakeArmNode(TUCKED)
    result = swing.swing(node, speed=1.5, measure=True)
    assert result.swung and set(result.motion) == {'duration', 'peak_speed', 'speed_at'}
    assert arm.is_tucked(node)


def test_motion_summary_speed_at_impact_and_peak():
    # wrist from -1.5 to 1.0 rad: speed ramps 0 -> 3 -> 1 rad/s
    samples = [(0.0, -1.5, 0.0), (0.4, -0.6, 3.0), (0.6, 0.2, 2.0), (1.0, 1.0, 1.0)]
    m = arm.motion_summary(samples, through=0.0)
    assert m['duration'] == pytest.approx(1.0)
    assert m['peak_speed'] == pytest.approx(3.0)
    assert m['speed_at'] == pytest.approx(3.0 + (0.6 / 0.8) * (2.0 - 3.0))   # 2.25 at yaw 0


def test_motion_summary_without_velocity_uses_the_slope():
    nan = float('nan')
    samples = [(0.0, -1.0, nan), (0.5, 1.0, nan)]
    m = arm.motion_summary(samples, through=0.0)
    assert m['peak_speed'] is None and m['speed_at'] == pytest.approx(4.0)


def test_motion_summary_empty():
    assert arm.motion_summary([]) == {'duration': None, 'peak_speed': None, 'speed_at': None}


def test_tracking_hooks_run_around_the_downswing_while_the_arm_is_still():
    node = FakeArmNode(TUCKED)
    events = []
    real_move = node.move_to_pose

    def move(pose, blocking=True, **k):
        events.append(('move', dict(pose)))
        real_move(pose, blocking)
    node.move_to_pose = move
    result = swing.swing(node, before_downswing=lambda: events.append(('aim',)),
                         after_downswing=lambda: events.append(('track',)) or 'the track')
    names = [e[0] if e[0] != 'move' else e[1] for e in events]
    i_aim, i_track = names.index(('aim')), names.index(('track'))
    assert names[i_aim + 1] == {'joint_wrist_yaw': swing.IMPACT_YAW}     # aim, then the downswing
    assert names[i_track - 1] == {'joint_wrist_yaw': swing.IMPACT_YAW}   # downswing, then track
    assert names[i_track + 1] == {'joint_lift': arm.LIFT_TOP}            # then raise and tuck
    assert result.after == 'the track'


# --- giving the robot the club ---

@pytest.mark.parametrize('start', [STOWED, TUCKED])
def test_hand_over_club_raises_opens_closes_then_tucks(start):
    node = FakeArmNode(start)
    assert startup.hand_over_club(node) is True
    assert node.moves[:4] == [
        {'joint_lift': arm.LIFT_TOP},
        {'joint_wrist_yaw': arm.WRIST_YAW_OUT},
        {'joint_gripper_finger_left': startup.GRIPPER_OPEN},
        {'joint_gripper_finger_left': startup.GRIPPER_CLOSED}]
    assert arm.is_tucked(node)



def test_move_and_measure_calls_on_pass_when_the_joint_passes(monkeypatch):
    """The stroke starts tracking when the wrist passes the ball (R4: it started ~2 s late)."""
    readings = iter([(0.0, -1.3, 0.0), (0.1, -0.6, 2.0), (0.2, -0.1, 2.0), (0.3, 0.3, 2.0),
                     (0.4, 0.8, 1.0), (0.5, 1.0, 0.0)])
    monkeypatch.setattr(arm, 'joint_sample', lambda node, j: next(readings, (0.6, 1.0, 0.0)))
    monkeypatch.setattr(arm.time, 'sleep', lambda s: None)
    monkeypatch.setattr(arm, 'clamp_to_limits', lambda node, pose, min_lift: pose)
    node = FakeArmNode()
    seen = []
    samples = arm.move_and_measure(node, 'joint_wrist_yaw', 1.0, on_pass=(0.0, lambda: seen.append(len(seen))))
    assert seen == [0] and len(samples) == 6
