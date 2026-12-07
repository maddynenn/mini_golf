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
nothing. There is no fake AMCL, so check_localization.py and play.py on the real
course (use_map: true) don't work; play.py in the test room does (the stroke_*
scenarios: python3 scripts/sim_run.py --speed 3 --scenario stroke_far play.py
--target 4.5 0.5 --no-ask).
"""
import argparse
import os
import sys

import _paths  # noqa: F401  (makes mini_golf importable)

SCRIPTS = os.path.dirname(os.path.abspath(__file__))

if __name__ == '__main__':
    p = argparse.ArgumentParser(description='Run a robot script against a simulated robot.',
                                usage='sim_run.py [options] SCRIPT [ARGS...]')
    p.add_argument('--scenario', default='open', help='open, club, empty, boxes, pin_touch, hit_check, approach, arc_box, search_hidden, search_open, approach_r2, approach_pin, stroke_open, stroke_far, stroke_box, stroke_stuck')
    p.add_argument('--speed', type=float, default=1.0, help='times faster than real time')
    p.add_argument('--ball', nargs=2, type=float, metavar=('X', 'Y'), help='put the ball here (odom)')
    p.add_argument('--pin', nargs=2, type=float, metavar=('X', 'Y'), help='put the pin here (odom)')
    p.add_argument('script')
    p.add_argument('args', nargs=argparse.REMAINDER)
    a = p.parse_args()
    from mini_golf.devtools.sim import runner, scenarios
    overrides = {k: tuple(v) for k, v in (('ball', a.ball), ('pin', a.pin)) if v is not None}
    world = scenarios.make(a.scenario, **overrides)
    script = a.script if os.path.exists(a.script) else os.path.join(SCRIPTS, a.script)
    code = runner.run(script, a.args, world, a.speed)
    snap = world.snapshot()
    ball = 'none' if snap['ball'] is None else f'({snap["ball"][0]:.3f}, {snap["ball"][1]:.3f})'
    pin = 'none' if snap['pin'] is None else f'({snap["pin"][0]:.3f}, {snap["pin"][1]:.3f})'
    print(f'\nsim: exit code {code}; ball {ball}, pin {pin}, robot '
          f'({snap["base"][0]:.3f}, {snap["base"][1]:.3f}, {snap["base"][2]:.3f}); events '
          f'{sorted(set(e for _, e in world.events))}')
    sys.exit(code)
