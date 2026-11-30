#!/usr/bin/env python3
"""Detection-only test. No driving, no swinging.

Tilts the head down, saves what the camera sees (and the white-threshold mask)
to output/debug/, then runs find_ball() a few times and prints the (x, y) it
reports in the map frame.

Needs the head camera (ros2 launch stretch_core d435i_low_resolution.launch.py)
and the navigation launch (the ball is reported in the map frame):

    python3 ~/mini_golf/scripts/run_detection.py

What good output looks like:
    - output/debug/debug_color.png shows the white golf ball somewhere in the frame.
    - output/debug/debug_mask.png shows the ball as a white blob on a black
      background (the mask is the white threshold; if the ball is missing/partial,
      lower WHITE_LOWER's V or raise WHITE_UPPER's S in perception/ball_detector.py;
      other white things showing up is OK -- the size and floor-height checks
      reject them).
    - find_ball -> the ball's map position, steady across the five readings.
"""
import time

import _paths  # noqa: F401  (makes mini_golf importable)

from mini_golf.perception import ball_detector
from mini_golf.ros_utils import run_node


def detect(node):
    ball_detector.setup(node)

    # Save the current frame + white mask so we can eyeball them.
    ball_detector.save_debug_images(node)

    # Run detection a few times (the ball/robot are still, so it should be steady).
    for i in range(5):
        ball = ball_detector.find_ball(node)
        node.get_logger().info(f'[{i}] find_ball -> {ball}')
        time.sleep(1.0)

    node.get_logger().info('Done. The readings should match where the ball really is (map frame).')


if __name__ == '__main__':
    run_node('detection_test', detect)
