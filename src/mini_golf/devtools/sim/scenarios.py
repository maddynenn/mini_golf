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
    # run_approach.py --ball 1.5 -1.0 --target 3.5 0.0: the ball ahead to the right.
    'approach': dict(ball=(1.5, -1.0), pin=(3.5, 0.0)),
    # The same, with a box where the club's follow-through goes (the pre-swing check refuses).
    'arc_box': dict(ball=(1.5, -1.0), pin=(3.5, 0.0), boxes=[(1.85, -0.85, 0.06, 0.3)]),
    # run_search.py --hint 2.7 0.0: the ball hidden behind a 60 cm tall box (the robot
    # has to drive to see it), and the same in the open.
    'search_hidden': dict(ball=(2.7, 0.05), pin=None, boxes=[(2.0, 0.0, 0.3, 0.6)]),
    'search_open': dict(ball=(2.1, -0.35), pin=None),
    # R2's 3.7: the ball at (1.5, -0.7), the pin at the target (2.5, 0), and two white
    # paper scraps where R2's false balls were (approach_r2); the same without them
    # (approach_pin). run_approach.py --target 2.5 0.0 [--ball 1.5 -1.0].
    'approach_r2': dict(ball=(1.5, -0.7), pin=(2.5, 0.0), decoys=[(2.72, -1.05, 0.025), (1.02, 0.82, 0.025)]),
    'approach_pin': dict(ball=(1.5, -0.7), pin=(2.5, 0.0)),
    # run_hit_check.py: the pin 2 m ahead; the person rolls the ball from 1 m short
    # of it: straight at it, then 6 cm past its edge, then well past it, then too slow.
    'hit_check': dict(ball=None, pin=(2.0, 0.0),
                      hand_rolls=[(1.0, 0.0), (1.0, 0.115), (1.0, 0.4), (0.6, 0.0)]),
}


def make(name, **overrides):
    """A World for scenario name, with keyword overrides (ball=, pin=, robot=, boxes=, room=)."""
    if name not in SCENARIOS:
        raise KeyError(f'unknown scenario {name!r}; choose from {sorted(SCENARIOS)}')
    kw = dict(SCENARIOS[name])
    kw.update(overrides)
    rolls = kw.pop('hand_rolls', None)
    w = World(**kw)
    w.hand_rolls = rolls          # the simulated person's hand rolls, in turn (runner.Answerer)
    return w
