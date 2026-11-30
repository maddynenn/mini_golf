#!/usr/bin/env python3
"""Play one shot: find the ball, line up behind it facing the hole, swing.

Needs launch/mini_golf_nav.launch.py running (start pose set in RViz) and the
head camera (ros2 launch stretch_core d435i_low_resolution.launch.py).

    python3 ~/mini_golf/scripts/play.py
"""
import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.game.play import play_hole
from mini_golf.ros_utils import run_node

if __name__ == '__main__':
    run_node('mini_golf', play_hole)
