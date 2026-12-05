"""Ready-made simulated rooms for scripts/sim_run.py (--scenario NAME).

The robot starts at the odom origin facing +x, stowed. Positions are odom (m).
"""
from mini_golf.devtools.sim.world import BALL_RADIUS, PIN_RADIUS_AT_BALL, World
from mini_golf.manipulation import swing

CLUB_HEAD = swing.CLUB_HEAD_AT_IMPACT   # where the club head hits at the start pose (config/club.yaml)
TOUCH = PIN_RADIUS_AT_BALL + BALL_RADIUS + 0.002   # ball centre to pin axis when touching (m)

SCENARIOS = {
    # Open floor: the ball ahead to the right, the pin further on.
    'open': dict(ball=(1.2, -0.4), pin=(3.5, 0.0)),
    # The ball already where the club head hits (for swing, track and calibration scripts).
    'club': dict(ball=CLUB_HEAD, pin=(3.5, -0.9)),
    # No ball yet (scripts ask for it to be placed).
    'empty': dict(ball=None, pin=(3.5, 0.0)),
    # Round boxes taller than the lidar, one near the pin.
    'boxes': dict(ball=(1.2, -0.4), pin=(3.5, 0.0), boxes=[(2.0, 0.6, 0.2, 0.4), (3.2, -0.8, 0.25, 0.5)]),
    # The ball touching the pin.
    'pin_touch': dict(ball=(1.5, -TOUCH), pin=(1.5, 0.0)),
}


def make(name, **overrides):
    """A World for scenario name, with keyword overrides (ball=, pin=, robot=, boxes=, room=)."""
    if name not in SCENARIOS:
        raise KeyError(f'unknown scenario {name!r}; choose from {sorted(SCENARIOS)}')
    kw = dict(SCENARIOS[name])
    kw.update(overrides)
    return World(**kw)
