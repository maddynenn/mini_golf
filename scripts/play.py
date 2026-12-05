#!/usr/bin/env python3
"""Play one shot: find the ball, line up beside it facing the target, swing.

Needs launch/mini_golf_nav.launch.py running and the head camera
(ros2 launch stretch_core d435i_low_resolution.launch.py). On the real course
(config/course.yaml use_map: true) set the start pose in RViz first: play.py
checks localization and stops if it fails. In test mode (use_map: false) the
target is target_from_start, measured from where the robot is now.

    python3 ~/mini_golf/scripts/play.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game.play import play_hole
from mini_golf.ros_utils import run_node

if __name__ == '__main__':
    run_node('mini_golf', play_hole)
