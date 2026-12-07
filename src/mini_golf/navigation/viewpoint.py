"""Where to stand to look for the ball (N3). Pure logic (no ROS).

    vp = choose_viewpoint(grid, point, robot_pose, last_seen=None)
    vp.x, vp.y, vp.yaw      a pose to drive to, facing the point (None if there is none)
    vp.range, vp.score, vp.reason

When the ball went out of sight (behind an obstacle, round a corner), the
robot drives somewhere it can see where the ball should be (point: the
tracker's predicted rest), then looks there (P6). The spot must be:
  - free for the robot's base: ROBOT_RADIUS + FOOTPRINT_MARGIN from obstacles;
  - reachable: in the same free area as the robot (a flood fill of the cells
    the base fits in), so Nav2 can get there;
  - MIN_RANGE..MAX_RANGE from the point (the camera finds the ball reliably up
    to ~3 m; much closer and the base could end up on it);
  - with a clear line of sight to the point on the obstacle map. Every obstacle
    is at least as tall as the lidar (17 cm), and the map doesn't know how tall
    they are, so a line through any obstacle counts as blocked (the camera at
    1.3 m might see over a low one, but not reliably).
Among those, it prefers (lowest score): short drives from the robot, spots near
the last-seen point (a reference, not a requirement: agreed with the project
owner), and a range near PREFERRED_RANGE. If where the robot already is works,
it stays (no drive).

The grid is world.obstacles.ObstacleGrid (map walls + lidar marks). The ball
itself isn't in it (it is lower than the lidar).
"""
import math
from collections import namedtuple

import cv2
import numpy as np

from mini_golf.robot_specs import ROBOT_RADIUS

FOOTPRINT_MARGIN = 0.10     # m added to the robot's radius
MIN_RANGE, MAX_RANGE = 1.0, 2.5     # m from the spot to the point
PREFERRED_RANGE = 1.5       # m
RING_STEP = 0.25            # m between the rings of candidates
ANGLE_STEP = math.radians(10)
SIGHT_STOP_SHORT = 0.05     # m: the line of sight ends this short of the point (the
                            # ball may lie right against a wall)
W_DRIVE = 1.0               # score per m driven (straight line from the robot)
W_REFERENCE = 0.5           # score per m from the last-seen point
W_RANGE = 1.5               # score per m away from PREFERRED_RANGE (more than W_DRIVE:
                            # a sure view is worth a slightly longer drive)

Viewpoint = namedtuple('Viewpoint', 'x y yaw range score reason')


def clearance():
    return ROBOT_RADIUS + FOOTPRINT_MARGIN


def line_of_sight(grid, a, b, stop_short=SIGHT_STOP_SHORT):
    """True if nothing on the grid blocks the straight line from a towards b
    (ending stop_short before b)."""
    d = math.dist(a, b)
    if d <= stop_short:
        return True
    f = (d - stop_short) / d
    return grid.segment_clear(a, (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f), 0.0)


def reachable_area(grid, start, radius=None):
    """Boolean array (grid cells): where the base fits (radius from obstacles)
    and can get to from start. None if start itself doesn't fit (then nothing
    is ruled out by reachability)."""
    radius = clearance() if radius is None else radius
    fits = grid.distance_field() >= radius + grid.resolution / 2
    col, row = grid.to_cell(*start)
    if not grid.inside(col, row) or not fits[row, col]:
        return None
    n, labels = cv2.connectedComponents(fits.astype(np.uint8), connectivity=8)
    return labels == labels[row, col]


def _ok(grid, area, xy, point, straight_from=None):
    """'' if a robot at xy can see point, else why not. straight_from: also need
    a straight path for the base from there (odometry driving, no planner)."""
    col, row = grid.to_cell(*xy)
    inside = grid.inside(col, row)
    if inside and not grid.is_free(xy[0], xy[1], clearance()):
        return 'not free for the base'
    if area is not None and (not inside or not area[row, col]):
        return 'not reachable'
    r = math.dist(xy, point)
    if not MIN_RANGE <= r <= MAX_RANGE:
        return f'{r:.1f} m from the point'
    if not line_of_sight(grid, xy, point):
        return 'no line of sight'
    if straight_from is not None and not grid.segment_clear(straight_from, xy, ROBOT_RADIUS):
        return 'no straight path there'
    return ''


def score(xy, point, robot_xy, last_seen=None):
    s = W_DRIVE * math.dist(xy, robot_xy) + W_RANGE * abs(math.dist(xy, point) - PREFERRED_RANGE)
    if last_seen is not None:
        s += W_REFERENCE * math.dist(xy, last_seen)
    return s


def candidates(point):
    """(x, y) on rings MIN_RANGE..MAX_RANGE round point, every ANGLE_STEP."""
    r = MIN_RANGE
    while r <= MAX_RANGE + 1e-9:
        n = int(round(2 * math.pi / ANGLE_STEP))
        for k in range(n):
            a = k * 2 * math.pi / n
            yield (point[0] + r * math.cos(a), point[1] + r * math.sin(a))
        r += RING_STEP


def choose_viewpoint(grid, point, robot_pose, last_seen=None, straight_path=False):
    """The best Viewpoint to look at point ((x, y), world frame) from, for a
    robot at robot_pose ((x, y, yaw)); last_seen: where the ball was last seen
    (a reference). The robot's own pose if it already works. None if no spot
    works (then ask for help). straight_path: only spots the base can drive to
    in a straight line (navigation/odom_drive.py has no planner)."""
    robot_xy = (robot_pose[0], robot_pose[1])
    area = reachable_area(grid, robot_xy)

    def facing(xy):
        return math.atan2(point[1] - xy[1], point[0] - xy[0])

    if _ok(grid, area, robot_xy, point) == '':
        return Viewpoint(robot_xy[0], robot_xy[1], facing(robot_xy), math.dist(robot_xy, point), 0.0,
                         'already in view from here')
    best = None
    for xy in candidates(point):
        if _ok(grid, area, xy, point, robot_xy if straight_path else None):
            continue
        s = score(xy, point, robot_xy, last_seen)
        if best is None or s < best.score:
            best = Viewpoint(xy[0], xy[1], facing(xy), math.dist(xy, point), s, 'best of the rings')
    return best
