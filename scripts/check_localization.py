#!/usr/bin/env python3
"""Check that AMCL knows where the robot is, before playing.

Needs the navigation launch running. Run it after setting "2D Pose Estimate" in
RViz:

    python3 ~/mini_golf/scripts/check_localization.py

Exit code 0 = localized, 1 = set the pose again. play.py runs the same check
(navigation/localization.py) and won't start if it fails. Each run is logged in
output/games/<time>_localization/ (game.json: the report, the AMCL pose, the
result; log.txt).
"""
import sys
import time

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game.record import GameRecord
from mini_golf.navigation import goal, localization
from mini_golf.ros_utils import run_node


def check(node, argv):
    rec = GameRecord('localization', note=' '.join(argv))
    rec.capture_logs(node)
    log = node.get_logger()
    with rec.guard():
        # a HelloNode spins in its own thread: just wait between looks
        ok, report = localization.check(node, lambda: time.sleep(0.1))
        for line in report:
            log.info(line)
        log.info('LOCALIZED' if ok else 'NOT LOCALIZED: set "2D Pose Estimate" in RViz again (click '
                 'where the robot really is, drag the way it faces), then rerun this')
        rec.event('localization', ok=ok, report=report, pose=goal.map_pose(node))
        rec.finish(result='localized' if ok else 'not localized')
    return ok


if __name__ == '__main__':
    sys.exit(0 if run_node('check_localization', check, sys.argv[1:]) else 1)
