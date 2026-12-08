#!/usr/bin/env python3
"""Run any robot script against a simulated robot (no robot, no ROS launch needed).

    python3 ~/mini_golf/scripts/sim_run.py [--scenario open] [--speed 4] SCRIPT [ARGS...]

    python3 ~/mini_golf/scripts/sim_run.py run_detection.py --frame base_link
    python3 ~/mini_golf/scripts/sim_run.py --scenario club run_swing.py --speed 2.0
    python3 ~/mini_golf/scripts/sim_run.py --scenario empty measure_club.py --no-save
    python3 ~/mini_golf/scripts/sim_run.py --ball 2 -0.5 --pin 3 0 run_track.py

SCRIPT is a script in scripts/ (or a path). The fake robot (devtools/sim) has
the head camera, lidar, arm and base; a simulated person answers the script's
prompts (places the ball, presses Enter...). It prints the script's log, then
where the ball, pin and robot ended up. --speed runs faster than real time.
Scenarios (devtools/sim/scenarios.py): open, club, empty, boxes, pin_touch.

Nothing is sent to a real robot: the sim uses its own ROS domain and publishes
nothing. --course (or a course_* scenario) runs the real-course mode
(use_map: true) against a fake AMCL and map server (devtools/sim/fake_amcl.py):

    python3 scripts/sim_run.py --speed 3 --scenario course_open play.py --target 2.5 0.0 --no-ask
    python3 scripts/sim_run.py --course --amcl-error 0.8 0.3 0.3 check_localization.py   # NOT LOCALIZED
"""
import argparse
import os
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

SCRIPTS = os.path.dirname(os.path.abspath(__file__))

if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Run a robot script against a simulated robot.',
                                usage='sim_run.py [options] SCRIPT [ARGS...]')
    p.add_argument('--scenario', default='open', help='a scenario in devtools/sim/scenarios.py (e.g. open, boxes, stroke_open, stroke_far, stroke_tape, course_open)')
    p.add_argument('--speed', type=float, default=1.0, help='times faster than real time')
    p.add_argument('--ball', nargs=2, type=float, metavar=('X', 'Y'), help='put the ball here (odom)')
    p.add_argument('--pin', nargs=2, type=float, metavar=('X', 'Y'), help='put the pin here (odom)')
    p.add_argument('--course', action='store_true',
                   help='the real-course mode (use_map: true): map frame, Nav2, the fake AMCL and map')
    p.add_argument('--amcl-error', nargs=3, type=float, metavar=('DX', 'DY', 'DYAW'),
                   help="the fake AMCL's estimate off by this (m, m, rad), as after a wrong 2D Pose Estimate")
    p.add_argument('script')
    p.add_argument('args', nargs=argparse.REMAINDER)
    a = p.parse_args()
    from mini_golf.devtools.sim import runner, scenarios
    overrides = {k: tuple(v) for k, v in (('ball', a.ball), ('pin', a.pin), ('amcl_error', a.amcl_error))
                 if v is not None}
    world = scenarios.make(a.scenario, **overrides)
    script = a.script if os.path.exists(a.script) else os.path.join(SCRIPTS, a.script)
    code = runner.run(script, a.args, world, a.speed,
                      course_mode=a.course or scenarios.is_course(a.scenario))
    snap = world.snapshot()
    ball = 'none' if snap['ball'] is None else f'({snap["ball"][0]:.3f}, {snap["ball"][1]:.3f})'
    pin = 'none' if snap['pin'] is None else f'({snap["pin"][0]:.3f}, {snap["pin"][1]:.3f})'
    print(f'\nsim: exit code {code}; ball {ball}, pin {pin}, robot '
          f'({snap["base"][0]:.3f}, {snap["base"][1]:.3f}, {snap["base"][2]:.3f}); events '
          f'{sorted(set(e for _, e in world.events))}')
    sys.exit(code)
