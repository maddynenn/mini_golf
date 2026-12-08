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
    # run_stroke.py: shots like the real robot's (R2's calibration: distance by speed,
    # the leftward bias, the scatter). The ball 1.2 m from the pin in the open; the
    # pin 4 m away (a lay-up); a box between the ball and the pin.
    'stroke_open': dict(ball=(1.5, -0.7), pin=(2.5, 0.0), calibrated_swing=True),
    'stroke_far': dict(ball=(1.2, -0.5), pin=(4.5, 0.5), calibrated_swing=True),
    'stroke_box': dict(ball=(1.0, -0.6), pin=(3.0, -0.6), boxes=[(2.0, -0.6, 0.25, 0.5)],
                       calibrated_swing=True),
    # R4 (2026-12-07): a box the first look can't see (the lidar sees it only from within
    # 0.8 m) where the planned shot's follow-through goes. run_stroke.py --target 2.5 0.4:
    # the pre-swing check finds it, the stroke re-plans with the lidar's view from there
    # and swings from a new stance.
    'stroke_close_box': dict(ball=(1.6, -0.77), pin=(2.5, 0.4), close_boxes=[(1.91, -0.49, 0.06, 0.4)],
                             calibrated_swing=True),
    # R4 (2026-12-07): tape and small white things on the floor, taken for the ball
    # once the tracker lost it. Two pieces of tape in view of the shot: one past the pin,
    # one beside the robot's path.
    'stroke_tape': dict(ball=(1.5, -0.7), pin=(2.5, 0.0), calibrated_swing=True,
                        decoys=[(3.1, 0.5, 0.022), (1.1, 0.35, 0.022)]),
    'hit_check_tape': dict(ball=None, pin=(2.0, 0.0), decoys=[(1.07, 0.6, 0.022), (2.6, -0.4, 0.022)],
                           hand_rolls=[(1.0, 0.0), (1.0, 0.115), (1.0, 0.4), (0.6, 0.0)]),
    # The real-course mode (use_map: true; the fake AMCL and map, devtools/sim/fake_amcl.py):
    # localized; the 2D Pose Estimate set wrong at the start; AMCL losing the robot after
    # it has driven 0.5 m (the next stroke's check finds it; the person sets the pose again).
    'course_open': dict(ball=(1.5, -0.7), pin=(2.5, 0.0), calibrated_swing=True),
    'course_wrong_start': dict(ball=(1.5, -0.7), pin=(2.5, 0.0), calibrated_swing=True,
                               amcl_error=(0.8, 0.3, 0.35)),
    'course_lost': dict(ball=(1.2, -0.5), pin=(4.5, 0.5), calibrated_swing=True,
                        amcl_events=[(0.5, (0.6, -0.4, 0.3), (0.4, 0.4, 0.3))]),
    # ...and the ball 4 cm from a wall 1.5 m to the robot's right: stuck (the 27 cm
    # putter head can't get to it from any direction)
    'stroke_stuck': dict(room=(-1.0, 4.0, -1.5, 1.5), ball=(1.2, -1.5 + 0.021 + 0.04), pin=(3.0, 0.0),
                         calibrated_swing=True),
    # run_hit_check.py: the pin 2 m ahead; the person rolls the ball from 1 m short
    # of it: straight at it, then 6 cm past its edge, then well past it, then too slow.
    'hit_check': dict(ball=None, pin=(2.0, 0.0),
                      hand_rolls=[(1.0, 0.0), (1.0, 0.115), (1.0, 0.4), (0.6, 0.0)]),
}


def is_course(name):
    """True for the scenarios that run in the real-course mode."""
    return name.startswith('course_')


def make(name, **overrides):
    """A World for scenario name, with keyword overrides (ball=, pin=, robot=, boxes=, room=)."""
    if name not in SCENARIOS:
        raise KeyError(f'unknown scenario {name!r}; choose from {sorted(SCENARIOS)}')
    kw = dict(SCENARIOS[name])
    kw.update(overrides)
    rolls = kw.pop('hand_rolls', None)
    calibrated = kw.pop('calibrated_swing', False)
    w = World(**kw)
    w.hand_rolls = rolls          # the simulated person's hand rolls, in turn (runner.Answerer)
    if calibrated:
        w.use_calibrated_swing()  # shots like the robot's (config/swing_calibration.yaml)
    return w
