#!/usr/bin/env python3
r"""Detection-only test. No driving, no swinging.

Tilts the head down, saves what the camera sees (and the white-threshold mask)
as PNG files, then runs find_ball() a few times and prints the (x, y) it reports.

Run with the sim up:
    ros2 launch stretch_simulation stretch_mujoco_driver.launch.py \
        mode:=navigation use_cameras:=true use_robocasa:=false
    source ~/ament_ws/install/setup.bash
    python3 ~/mini_golf/organization/detection_test.py

If the GUI image viewers are flaky in WSL, just open the saved PNGs from Windows:
    \\wsl.localhost\Ubuntu-22.04\home\confi\mini_golf\organization\debug_color.png
    \\wsl.localhost\Ubuntu-22.04\home\confi\mini_golf\organization\debug_mask.png

What good output looks like:
    - debug_color.png shows the white golf ball somewhere in the frame.
    - debug_mask.png shows the ball as a white blob on a black background
      (the mask is the white threshold; if the ball is missing/partial, lower
       WHITE_LOWER's V or raise WHITE_UPPER's S in detection.py; other white
       things showing up is OK -- the size and floor-height checks reject them).
    - find_ball -> (~0.8, ~0.0), matching the ball's spot in scene.xml.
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

    node.get_logger().info('Done. Ball should read about (0.8, 0.0) in odom.')


if __name__ == '__main__':
    run_node('detection_test', detect)
