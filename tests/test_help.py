"""Tests for asking a person (F4)."""
import time

import pytest

from fake_arm import FakeArmNode

help = pytest.importorskip('mini_golf.game.help')
arm = pytest.importorskip('mini_golf.manipulation.arm')


def answers(*lines):
    it = iter(lines)

    def read():
        line = next(it)
        if isinstance(line, BaseException):
            raise line
        return line
    return read


def warnings(node):
    return [msg for level, msg in node.logs if level == 'warn']


def test_enter_continues():
    node = FakeArmNode()
    assert help.prompt(node, 'Place the ball', input_fn=answers('')) == ''
    assert 'Place the ball (press Enter)' in warnings(node)


def test_choices_ask_again_until_valid():
    node = FakeArmNode()
    assert help.prompt(node, 'Hit?', choices=['y', 'n'], input_fn=answers('maybe', ' Y ')) == 'y'
    assert sum('Hit? (type y / n' in w for w in warnings(node)) == 2


def test_closed_terminal_returns_none():
    node = FakeArmNode()
    assert help.prompt(node, 'Hello', input_fn=answers(EOFError())) is None


def test_reminder_while_waiting():
    node = FakeArmNode()

    def slow():
        time.sleep(0.25)
        return ''
    assert help.prompt(node, 'Waiting', repeat_every=0.1, input_fn=slow) == ''
    assert any(w.startswith('still waiting: Waiting') for w in warnings(node))


def test_ask_for_help_tucks_the_club_first(monkeypatch):
    monkeypatch.setattr(arm.time, 'sleep', lambda s: None)
    node = FakeArmNode({'joint_lift': 0.33, 'wrist_extension': 0.2, 'joint_wrist_yaw': 1.0})
    order = []
    node_move = node.move_to_pose
    node.move_to_pose = lambda pose, blocking=True: (order.append('move'), node_move(pose, blocking))

    def read():
        order.append('asked')
        return ''
    assert help.ask_for_help(node, 'ball stuck', input_fn=read) == ''
    assert arm.is_tucked(node) and order[-1] == 'asked' and 'move' in order
    assert ('error', 'HELP NEEDED: ball stuck') in node.logs


def test_ask_for_help_is_noted_in_the_runs_record(tmp_path, monkeypatch):
    record = pytest.importorskip('mini_golf.game.record')
    monkeypatch.setattr(record, 'LAST', None)
    node = FakeArmNode()
    help.ask_for_help(node, 'no record yet', input_fn=answers(''))     # no record: nothing breaks
    rec = record.GameRecord('game', base_dir=str(tmp_path), settings={})
    assert help.ask_for_help(node, 'ball stuck', choices=['y', 's'], input_fn=answers('s')) == 's'
    assert [(h['reason'], h['answer']) for h in record.load(rec.dir)['help']] == [('ball stuck', 's')]
