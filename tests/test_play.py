"""Tests for the game loop's decisions between strokes (G5)."""
import pytest

play = pytest.importorskip('mini_golf.game.play')
next_step = play.next_step


def test_hit_ends_the_hole():
    assert next_step('hit', (1.0, 0.0), 0, True).action == 'done'


@pytest.mark.parametrize('result', ['miss', 'unsure'])
def test_miss_plays_on_from_the_hint(result):
    s = next_step(result, (2.0, 0.5), 0, True)
    assert s.action == 'next' and s.hint == (2.0, 0.5)
    assert next_step(result, (2.0, 0.5), 0, False).action == 'next'     # no person needed


def test_stuck_looks_in_view_next_or_stops_without_a_person():
    s = next_step('stuck', (1.0, 0.0), 0, True)
    assert s.action == 'next' and s.hint is None
    assert next_step('stuck', None, 0, False).action == 'stop'


def test_not_found_asks_or_stops():
    s = next_step('not found', None, 0, True)
    assert s.action == 'help' and s.hint is None and 'Enter' in s.message
    assert next_step('not found', None, 0, False).action == 'stop'


def test_failed_retries_then_asks_then_gives_up():
    assert next_step('failed', (1.0, 0.0), 1, True) == play.Step('next', (1.0, 0.0), '')
    assert next_step('failed', None, play.MAX_FAILS, True).action == 'help'
    assert next_step('failed', None, play.MAX_FAILS, False).action == 'stop'
    assert next_step('failed', None, play.GIVE_UP_FAILS, True).action == 'stop'


def test_dry_run_and_unknown_results_stop():
    assert next_step('lined up', None, 0, True).message == 'dry run'
    assert next_step('???', None, 0, True).action == 'stop'
