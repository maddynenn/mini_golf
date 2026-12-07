"""Tests for the R2 (3.7) fixes to the approach: picking the ball nearest where
it should be, several ball-like things, safety along each move."""
import math
import os
import sys

import pytest

ap = pytest.importorskip('mini_golf.navigation.approach')
club = pytest.importorskip('mini_golf.manipulation.club')
sys.path.insert(0, os.path.dirname(__file__))


def test_path_clearance():
    assert ap.path_clearance((0.5, 0.0), (1.0, 0.0)) == pytest.approx(0.0)      # straight through it
    assert ap.path_clearance((0.5, -0.3), (1.0, 0.0)) == pytest.approx(0.3)
    assert ap.path_clearance((0.5, -0.3), (0.2, 0.0)) == pytest.approx(math.hypot(0.3, 0.3))
    assert ap.path_clearance((0.0, -0.7), (0.0, -0.6)) == pytest.approx(0.1)   # a sidestep onto it


def test_a_translate_that_would_pass_too_close_is_refused():
    near_model = club.ClubModel([(0.2, 0.0, -0.3), (0.4, 0.0, -0.5)])     # head 0.3 m out at 0.2
    c = ap.plan_correction((0.55, -0.3), 0.0, 0.2, near_model)
    assert c.kind == 'fail' and 'too close' in c.reason


def test_a_sidestep_onto_the_ball_is_refused():
    model = club.ClubModel([(0.05, -0.009, -0.5823), (0.45, -0.0138, -0.9866)])
    bx = model.head(0.2)[0] + ap.PRE_IMPACT_AHEAD
    # a ball far out to the right: the sidestep goes towards it, but only until the
    # ball is at the middle of the arm's reach, so the base's path stays clear of it
    c = ap.plan_correction((bx, -1.5), 0.0, 0.2, model)
    assert c.kind == 'sidestep'
    assert ap.path_clearance((bx, -1.5), (0.0, c.value)) >= ap.MIN_BASE_TO_BALL


def _view(ball, decoys=(), joints=None, aim=(1.2, -0.5, 0.0)):
    import test_robot_body as trb
    from mini_golf.devtools.sim import world as wm
    real = wm.World

    def with_decoys(**kw):
        return real(decoys=decoys, **kw)
    wm.World = with_decoys
    try:
        return trb._sim_view(ball, joints or {'joint_lift': 1.05, 'wrist_extension': 0.2,
                                               'joint_wrist_yaw': 3.05}, aim)
    finally:
        wm.World = real


def test_detect_ball_near_picks_the_nearest_and_refuses_far_ones():
    bd = pytest.importorskip('mini_golf.perception.ball_detector')
    n = _view((1.2, -0.7), decoys=[(1.4, -0.2, 0.025)])
    found = bd.detect_balls(n, 'base_link', quiet=True)
    assert len(found) == 2
    d = bd.detect_ball(n, 'base_link', quiet=True, near=(1.2, -0.7), near_radius=0.2)
    assert d is not None and (d.x, d.y) == pytest.approx((1.2, -0.7), abs=0.03)
    d = bd.detect_ball(n, 'base_link', quiet=True, near=(1.4, -0.2), near_radius=0.2)
    assert (d.x, d.y) == pytest.approx((1.4, -0.2), abs=0.03)                  # the decoy, if asked
    assert bd.detect_ball(n, 'base_link', quiet=True, near=(2.5, 0.5), near_radius=0.3) is None


def test_ball_candidates_groups_over_frames(monkeypatch):
    bd = pytest.importorskip('mini_golf.perception.ball_detector')
    n = _view((1.2, -0.7), decoys=[(1.4, -0.2, 0.025)])
    monkeypatch.setattr(bd, 'wait_for_fresh_frames', lambda node, timeout: True)
    c = bd.ball_candidates(n, 'base_link', n=3)
    assert len(c) == 2 and all(k == 3 for _, _, k in c)
