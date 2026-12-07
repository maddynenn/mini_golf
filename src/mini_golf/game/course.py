"""The course, read from config/course.yaml.

    USE_MAP                 True = real course (map frame), False = test room (odom)
    world_frame()           'map' or 'odom': the frame every game position is in
    TARGET                  (x, y) of the target in the map frame (m), used when USE_MAP
    TARGET_FROM_START       test room: target (ahead, left) of the start pose (m)
    target_position(start)  the target (x, y) in world_frame(), for either mode
    TARGET_SHAPE            the target's size and colour (a TargetShape)
    FALLBACK_BALL_DISTANCE  m straight ahead to assume the ball is if it isn't found
    TEST_ROOM_DRIVER        test room: 'odom_drive' or 'nav2' (launch with use_map:=false)
    uses_nav2()             True if drives go through Nav2 (course, or test room with nav2)

The target (a bowling pin for now) is the object the ball has to touch. Its
position is set in config/course.yaml, either by hand or by clicking it in RViz
with scripts/set_target.py (which calls save_target()).

Older course.yaml files called the target "hole" (hole: / hole_from_start:);
those keys are still read, and HOLE, HOLE_FROM_START, hole_from_start() and
save_hole() remain as aliases.
"""
import math
import re
from collections import namedtuple

import yaml

from mini_golf import paths

TargetShape = namedtuple('TargetShape', 'name height max_diameter base_diameter '
                                        'diameter_at_ball_height colour')

# A standard bowling pin, used if course.yaml has no target_shape block.
DEFAULT_TARGET_SHAPE = TargetShape(name='bowling_pin', height=0.381, max_diameter=0.121,
                                   base_diameter=0.052, diameter_at_ball_height=0.086,
                                   colour='white')


def _get(course, key, old_key, default=None):
    """course[key], else the pre-rename course[old_key], else default."""
    if key in course:
        return course[key]
    if old_key in course:
        return course[old_key]
    if default is None:
        raise KeyError(f'{paths.COURSE_FILE} has no "{key}:" line')
    return default


def _shape(block):
    if not block:
        return DEFAULT_TARGET_SHAPE
    fields = DEFAULT_TARGET_SHAPE._asdict()
    unknown = set(block) - set(fields)
    if unknown:
        raise KeyError(f'unknown target_shape keys in {paths.COURSE_FILE}: {sorted(unknown)}')
    fields.update(block)
    return TargetShape(**{k: (v if k in ('name', 'colour') else float(v))
                          for k, v in fields.items()})


with open(paths.COURSE_FILE) as _f:
    _course = yaml.safe_load(_f)

USE_MAP = bool(_course.get('use_map', True))
TARGET = tuple(float(c) for c in _get(_course, 'target', 'hole'))    # map frame
TARGET_FROM_START = tuple(float(c) for c in
                          _get(_course, 'target_from_start', 'hole_from_start', (3.0, 0.0)))
TARGET_SHAPE = _shape(_course.get('target_shape'))
FALLBACK_BALL_DISTANCE = float(_course['fallback_ball_distance'])
TEST_ROOM_DRIVERS = ('odom_drive', 'nav2')
TEST_ROOM_DRIVER = str(_course.get('test_room_driver', 'odom_drive'))
if TEST_ROOM_DRIVER not in TEST_ROOM_DRIVERS:
    raise ValueError(f'course.yaml test_room_driver must be one of {TEST_ROOM_DRIVERS}, '
                     f'not {TEST_ROOM_DRIVER!r}')


def uses_nav2(use_map=None, driver=None):
    """True if the robot drives with Nav2: on the course always, in the test room
    if test_room_driver is nav2 (the navigation launch with use_map:=false makes
    map = odom, so odom positions are Nav2 goals as they are)."""
    use_map = USE_MAP if use_map is None else use_map
    driver = TEST_ROOM_DRIVER if driver is None else driver
    return use_map or driver == 'nav2'


def world_frame():
    """The frame all game positions (ball, target, robot) are in."""
    return 'map' if USE_MAP else 'odom'


def target_from_start(start_pose):
    """Test room: the target (x, y) in the frame of start_pose (x, y, yaw),
    TARGET_FROM_START = (ahead, left) metres from it."""
    x, y, yaw = start_pose
    ahead, left = TARGET_FROM_START
    return (x + ahead * math.cos(yaw) - left * math.sin(yaw),
            y + ahead * math.sin(yaw) + left * math.cos(yaw))


def target_position(start_pose=None):
    """The target (x, y) in world_frame().

    On the course this is TARGET. In the test room it is measured from the pose
    the robot started the game at, so pass start_pose (odom x, y, yaw) there.
    """
    if USE_MAP:
        return TARGET
    if start_pose is None:
        raise ValueError('test room (use_map: false): target_position() needs the start pose')
    return target_from_start(start_pose)


_TARGET_LINE = re.compile(r'^(target|hole):.*$', re.MULTILINE)


def save_target(x, y, path=paths.COURSE_FILE):
    """Write the target (map frame, m) into course.yaml, keeping the file's comments.

    Only the `target: [x, y]` line (or an old `hole:` line, which becomes
    `target:`) is replaced. Code that already imported this module keeps the
    old TARGET until it is restarted.
    """
    with open(path) as f:
        text = f.read()
    new_line = f'target: [{x:.3f}, {y:.3f}]'
    text, n = _TARGET_LINE.subn(new_line, text, count=1)
    if n == 0:
        raise ValueError(f'no "target:" line in {path}')
    with open(path, 'w') as f:
        f.write(text)


# --- Pre-rename names (the target used to be called the hole) ---
HOLE = TARGET
HOLE_FROM_START = TARGET_FROM_START
hole_from_start = target_from_start
save_hole = save_target
