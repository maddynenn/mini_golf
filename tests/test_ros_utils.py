"""Tests for the shared ROS helpers: the quiet logger and the quiet floor pose (R4:
the terminal flooded and the prompts scrolled away)."""
import math
from types import SimpleNamespace

import pytest

ros_utils = pytest.importorskip('mini_golf.ros_utils')


class Real:
    def __init__(self):
        self.lines = []

    def info(self, m, *a, **k):
        self.lines.append(('info', m))

    def warn(self, m, *a, **k):
        self.lines.append(('warn', m))

    def error(self, m, *a, **k):
        self.lines.append(('error', m))


def test_quiet_lines_go_to_the_file_not_the_terminal(tmp_path):
    real = Real()
    q = ros_utils.QuietLogger(real, str(tmp_path / 'logs' / 'x.log'))
    q.info("move_to_pose: joints=['joint_head_pan'] pos=[0.1]")
    q.info('find_ball: blob at (3, 4) has no valid depth, skipping')
    q.info("Moving: {'joint_lift': 1.05}")
    q.info('shot 2:  +30 deg ...')
    q.info('shot 1:  +35 deg ...')
    q.info('Tracking: roll the ball now')
    q.warn('find_ball: something odd')                  # warnings always show
    assert real.lines == [('info', 'shot 1:  +35 deg ...'), ('info', 'Tracking: roll the ball now'),
                          ('warn', 'find_ball: something odd')]
    text = (tmp_path / 'logs' / 'x.log').read_text()
    assert 'move_to_pose' in text and 'Tracking: roll the ball now' in text and len(text.splitlines()) == 7


def test_quiet_logger_works_with_the_real_ros_logger(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.logging import get_logger
    q = ros_utils.QuietLogger(get_logger('quiet_test'), str(tmp_path / 'q.log'))
    for _ in range(2):                  # rclpy refuses a severity change from one line
        q.info('Moving: {}')
        q.info('hello')
        q.warn('careful')
        q.error('bad')
    assert rclpy is not None


def test_floor_pose_of_a_hello_node_prints_nothing(capsys):
    hm = pytest.importorskip('hello_helpers.hello_misc')

    class Node(hm.HelloNode):
        def __init__(self):                                # no ROS
            yaw = 0.5
            tf = SimpleNamespace(transform=SimpleNamespace(
                translation=SimpleNamespace(x=1.0, y=2.0, z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))),
                header=SimpleNamespace(stamp='now'))
            self.tf2_buffer = SimpleNamespace(lookup_transform=lambda *a: tf)
    (x, y, a), stamp = ros_utils.floor_pose(Node())
    assert (x, y, stamp) == (1.0, 2.0, 'now') and a == pytest.approx(0.5)
    assert capsys.readouterr().out == ''


def test_floor_pose_of_another_node_uses_its_own():
    n = SimpleNamespace(get_robot_floor_pose_xya=lambda: ([3.0, 4.0, 0.1], None))
    assert ros_utils.floor_pose(n)[0] == [3.0, 4.0, 0.1]
