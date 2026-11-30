"""The course layout, read from config/course.yaml.

    HOLE                    (x, y) of the hole in the map frame (m)
    FALLBACK_BALL_DISTANCE  m straight ahead to assume the ball is if it isn't found

The hole is not detected: it is set by hand in config/course.yaml.
"""
import yaml

from mini_golf import paths

with open(paths.COURSE_FILE) as _f:
    _course = yaml.safe_load(_f)

HOLE = tuple(float(c) for c in _course['hole'])
FALLBACK_BALL_DISTANCE = float(_course['fallback_ball_distance'])
