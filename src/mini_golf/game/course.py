"""The course layout, read from config/course.yaml.

    USE_MAP                 True = real course (map frame), False = test mode (odom)
    HOLE                    (x, y) of the hole in the map frame (m), used when USE_MAP
    HOLE_FROM_START         test mode: hole (ahead, left) of the start pose (m);
                            hole_from_start(pose) turns it into an odom point
    FALLBACK_BALL_DISTANCE  m straight ahead to assume the ball is if it isn't found

The hole is not detected: it is set in config/course.yaml, either by hand or by
clicking it in RViz with scripts/set_hole.py (which calls save_hole()).
"""
import math
import re

import yaml

from mini_golf import paths

with open(paths.COURSE_FILE) as _f:
    _course = yaml.safe_load(_f)

HOLE = tuple(float(c) for c in _course['hole'])     # map frame, used when USE_MAP
USE_MAP = bool(_course.get('use_map', True))
HOLE_FROM_START = tuple(float(c) for c in _course.get('hole_from_start', (3.0, 0.0)))


def hole_from_start(start_pose):
    """Test mode: the hole (x, y) in the frame of start_pose (x, y, yaw), placed
    HOLE_FROM_START = (ahead, left) metres from it."""
    x, y, yaw = start_pose
    ahead, left = HOLE_FROM_START
    return (x + ahead * math.cos(yaw) - left * math.sin(yaw),
            y + ahead * math.sin(yaw) + left * math.cos(yaw))
FALLBACK_BALL_DISTANCE = float(_course['fallback_ball_distance'])


_HOLE_LINE = re.compile(r'^hole:.*$', re.MULTILINE)


def save_hole(x, y, path=paths.COURSE_FILE):
    """Write the hole (map frame, m) into course.yaml, keeping the file's comments.

    Only the `hole: [x, y]` line is replaced. Code that already imported this
    module keeps the old HOLE until it is restarted.
    """
    with open(path) as f:
        text = f.read()
    new_line = f'hole: [{x:.3f}, {y:.3f}]'
    text, n = _HOLE_LINE.subn(new_line, text, count=1)
    if n == 0:
        raise ValueError(f'no "hole:" line in {path}')
    with open(path, 'w') as f:
        f.write(text)
