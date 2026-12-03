"""A fake HelloNode for the arm: records every move_to_pose() and keeps
/joint_states up to date, so tests can check the order of arm moves."""
from types import SimpleNamespace

STOWED = {'joint_lift': 0.2, 'wrist_extension': 0.0, 'joint_wrist_yaw': 3.4,
          'joint_gripper_finger_left': 0.0}


class FakeArmNode:
    def __init__(self, joints=None, publish_joint_states=True):
        self.joints = dict(STOWED if joints is None else joints)
        self.publish_joint_states = publish_joint_states
        self.moves = []          # every pose sent to move_to_pose (positions only), in order
        self.goals = []          # the same, as sent (with any velocity/acceleration)
        self.history = []        # the full joint dict after each move
        self.modes = []
        self.logs = []
        log = lambda level: (lambda msg, *a, **k: self.logs.append((level, msg)))  # noqa: E731
        self._logger = SimpleNamespace(info=log('info'), warn=log('warn'), error=log('error'))

    @property
    def joint_state(self):
        if not self.publish_joint_states:
            return None
        return SimpleNamespace(name=list(self.joints), position=list(self.joints.values()),
                               velocity=[0.0] * len(self.joints))

    def get_logger(self):
        return self._logger

    def switch_to_position_mode(self):
        self.modes.append('position')

    def switch_to_navigation_mode(self):
        self.modes.append('navigation')

    def move_to_pose(self, pose, blocking=True, custom_contact_thresholds=False):
        """Moves instantly. Goals may be a position or (position, velocity[, acceleration]),
        as HelloNode.move_to_pose() takes; moves records positions only, goals the raw goals."""
        self.goals.append(dict(pose))
        positions = {j: (g[0] if isinstance(g, (tuple, list)) else g) for j, g in pose.items()}
        self.moves.append(positions)
        self.joints.update(positions)
        self.history.append(dict(self.joints))
