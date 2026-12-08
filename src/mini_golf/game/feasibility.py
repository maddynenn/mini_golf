"""Can the robot play this shot, is this ball playable at all, and how far is a
spot from the pin by ball path (G2). Pure logic (no ROS), for shot planning
(G3) and the approach (N2/N4).

    s = stance(grid, ball, direction)     Stance(ok, pose, problems)
    p = playable(grid, ball)              Playability(ok, directions, why)
    f = distance_field(grid, target)      f.value(x, y): metres by ball path to touching the pin

The grid is world.obstacles.ObstacleGrid (map walls + lidar marks; every
obstacle is at least as tall as the lidar, 17 cm). The ball isn't in it.

A stance for a direction (where the ball should go) is the shot pose
(game/shot.py: the club head on the ball, the robot facing the direction minus
the swing's ~28 deg leftward bias, the ball ~0.75 m off its right side). It is
ok if:
  - the base fits there, at the pre-impact pose (N4 lines up 0.2 m back) and at
    the staging pose (N2 stops 0.5 m back), each with FOOTPRINT_MARGIN, and the
    straight line between them is clear (N4 drives along it);
  - nothing is where the club sweeps: from the wrist yaw axis out to the
    club's reach + CLUB_TOE (the putter head is longer than the ball) +
    SWEEP_REACH_MARGIN, between the backswing and the follow-through +
    SWEEP_ANGLE_MARGIN, + CLUB_MARGIN. The same area as the pre-swing check
    (game/preswing.py, which uses these margins): R4 (2026-12-07) planned a shot
    whose follow-through passed just inside the check's margins at a box, and
    the check then called the swing off instead of the planner going round it.
    The pin is left out of this (arc_grid = without_pin(grid, pin)): R5
    (2026-12-08) the follow-through sweeps the shot line out to ~0.65 m past
    the ball, so with the pin in the arc no shot within ~0.6 m of the pin could
    be aimed at it, and the planner nudged the ball sideways instead, stroke
    after stroke. It stays an obstacle for the base.
A ball is playable if some direction (of N_DIRECTIONS) has an ok stance and a
free run of at least MIN_FREE_RUN for the ball (not straight into a wall).
"""
import math
from collections import namedtuple

import numpy as np

from mini_golf.game import shot
from mini_golf.robot_specs import ARM_END_OUT_AT_NO_EXTENSION, ROBOT_RADIUS

BALL_RADIUS = 0.021335
FOOTPRINT_MARGIN = 0.05     # m beyond the robot's radius
CLUB_MARGIN = 0.03          # m: obstacles this close to the club's sweep count as in it
PUTTER_HEAD_LENGTH = 0.27   # m, along the face (measured after R2, the new club)
CLUB_TOE = PUTTER_HEAD_LENGTH / 2   # m the putter head reaches past the ball's centre, away
                            # from the wrist (and as far towards it), assuming the shaft
                            # meets the head at its middle
ARC_INNER = 0.10            # m from the wrist: closer is the arm itself (over the base)
SWEEP_REACH_MARGIN = 0.10   # m beyond the club's reach + CLUB_TOE (the extension N4 picks
                            # can differ from the planned one by several cm)
SWEEP_ANGLE_MARGIN = math.radians(15)   # rad past the follow-through
ARC_STEP = math.radians(5)  # rad between the sampled club angles
N_DIRECTIONS = 36
MIN_FREE_RUN = 0.30         # m the ball must be able to roll before reaching an obstacle
PIN_ARC_IGNORE = 0.16       # m round the pin left out of the swing-arc checks: its widest
                            # radius (6 cm) + the lidar's estimate and marks being off
                            # (R5: the pin's cells were ~6 cm from its estimate) + a cell

Stance = namedtuple('Stance', 'ok pose problems')
Playability = namedtuple('Playability', 'ok directions why')
# directions: the directions (rad) with an ok stance and a free run.


def _swing_angles():
    from mini_golf.manipulation import swing
    return swing.BACKSWING_YAW, swing.IMPACT_YAW


def _club(extension, club_model):
    """(wrist (x, y) in base_link, reach): as robot_body.club_head and preswing."""
    if club_model is None:
        from mini_golf.manipulation import club
        club_model = club.CLUB
    hx, hy = club_model.head(extension)
    wrist = (hx, -(ARM_END_OUT_AT_NO_EXTENSION + extension))
    return wrist, wrist[1] - hy, (hx, hy)


def arc_points(pose, extension=None, club_model=None, from_yaw=None, to_yaw=None):
    """World (x, y) points covering the area the club sweeps for a robot at pose."""
    from mini_golf.manipulation import swing
    extension = swing.ARM_EXTENSION if extension is None else extension
    lo, hi = _swing_angles() if from_yaw is None else (from_yaw, to_yaw)
    hi += SWEEP_ANGLE_MARGIN               # the backswing end needs none: the wrist stops
                                           # short of BACKSWING_YAW (R3: ~-1.29 rad)
    wrist, reach, _ = _club(extension, club_model)
    outer = reach + CLUB_TOE + SWEEP_REACH_MARGIN
    c, s = math.cos(pose[2]), math.sin(pose[2])
    pts = []
    n = max(2, int(math.ceil((hi - lo) / ARC_STEP)) + 1)
    for a in np.linspace(lo, hi, n):
        for r in np.append(np.arange(ARC_INNER, outer, 0.05), outer):
            bx, by = wrist[0] + r * math.sin(a), wrist[1] - r * math.cos(a)   # base_link
            pts.append((pose[0] + c * bx - s * by, pose[1] + s * bx + c * by))
    return pts


def without_pin(grid, pin, radius=PIN_ARC_IGNORE):
    """A copy of grid with the pin ((x, y), or None: unchanged) left out, for the
    swing-arc check (stance's arc_grid)."""
    if pin is None:
        return grid
    g = grid.copy()
    g.ignore_disc(pin[0], pin[1], radius)
    return g


def stance(grid, ball, direction, extension=None, club_model=None, bias=None, arc_grid=None):
    """Stance for sending the ball at ball ((x, y)) in direction (rad). arc_grid:
    the grid for the swing-arc check (default grid; without_pin(grid, pin) to
    let the club sweep over the pin); the base is checked on grid."""
    from mini_golf.manipulation import swing
    extension = swing.ARM_EXTENSION if extension is None else extension
    _, _, head = _club(extension, club_model)
    pose = shot.shot_pose_for(ball, direction, head, bias)
    pre = shot.pre_impact_pose(pose)
    staging = shot.staging_pose(pose)
    keep = ROBOT_RADIUS + FOOTPRINT_MARGIN
    problems = []
    for name, p in (('shot pose', pose), ('pre-impact pose', pre), ('staging pose', staging)):
        if not grid.is_free(p[0], p[1], keep):
            problems.append(f'no room for the base at the {name}')
    if not problems and not grid.segment_clear(staging[:2], pose[:2], ROBOT_RADIUS):
        problems.append('something between the staging and shot poses')
    arc_grid = grid if arc_grid is None else arc_grid
    blocked = [p for p in arc_points(pose, extension, club_model)
               if arc_grid.distance_to_obstacle(*p) < CLUB_MARGIN]
    if blocked:
        problems.append(f'an obstacle in the swing arc (near ({blocked[0][0]:.2f}, {blocked[0][1]:.2f}))')
    return Stance(not problems, pose, problems)


def free_run(grid, ball, direction, max_run=MIN_FREE_RUN):
    """How far (m, up to max_run) the ball can roll in direction before an obstacle."""
    return grid.ray_cast(ball, direction, max_range=max_run, radius=BALL_RADIUS)[0]


def playable(grid, ball, n=N_DIRECTIONS, extension=None, club_model=None, bias=None):
    """Playability of the ball at ball: the directions with an ok stance and a
    free run of MIN_FREE_RUN."""
    if not grid.is_free(ball[0], ball[1], BALL_RADIUS):
        return Playability(False, [], 'the ball is in an obstacle')
    good, why = [], {}
    for k in range(n):
        d = 2 * math.pi * k / n
        if free_run(grid, ball, d) < MIN_FREE_RUN - 1e-9:
            why['into an obstacle'] = why.get('into an obstacle', 0) + 1
            continue
        s = stance(grid, ball, d, extension, club_model, bias)
        if s.ok:
            good.append(d)
        else:
            key = s.problems[0].split(' (')[0]
            why[key] = why.get(key, 0) + 1
    if good:
        return Playability(True, good, f'{len(good)} of {n} directions')
    return Playability(False, [], 'no direction: ' + ', '.join(f'{v} {k}' for k, v in why.items()))


# --- distance by ball path ---

class DistanceField:
    """Metres by ball path (keeping BALL_RADIUS off obstacles) from each grid
    cell to touching the target; inf where the ball can't get to it."""

    def __init__(self, grid, dist):
        self.grid, self.dist = grid, dist

    def value(self, x, y):
        col, row = self.grid.to_cell(x, y)
        if not self.grid.inside(col, row):
            return math.inf
        return float(self.dist[row, col])


def _span(n, d):
    """(slice of a, slice of b) along an axis of length n with b = a + d."""
    return slice(max(0, -d), n - max(0, d)), slice(max(0, d), n - max(0, -d))


def distance_field(grid, target, target_radius=0.043):
    """DistanceField to the target at (x, y) (its radius at ball height,
    target_radius). Shortest paths on the grid (8-connected, Dijkstra) through
    cells the ball fits in; the target's own cells (an obstacle to the lidar)
    are where the paths end."""
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import dijkstra
    res = grid.resolution
    h, w = grid.height, grid.width
    rows, cols = np.mgrid[0:h, 0:w]
    xs = grid.origin[0] + (cols + 0.5) * res
    ys = grid.origin[1] + (rows + 0.5) * res
    to_target = np.hypot(xs - target[0], ys - target[1])
    goal = to_target <= target_radius + BALL_RADIUS + res
    free = (grid.distance_field() >= BALL_RADIUS + res / 2) | goal
    idx = -np.ones((h, w), int)
    idx[free] = np.arange(free.sum())
    src, dst, cost = [], [], []
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        ra, rb = _span(h, dr)                 # rows of cell a, and of its neighbour b = a + (dr, dc)
        ca, cb = _span(w, dc)
        both = free[ra, ca] & free[rb, cb]
        ia, ib = idx[ra, ca][both], idx[rb, cb][both]
        c = res * math.hypot(dr, dc)
        src += [ia, ib]
        dst += [ib, ia]
        cost += [np.full(len(ia), c), np.full(len(ia), c)]
    n = int(free.sum())
    g = csr_matrix((np.concatenate(cost), (np.concatenate(src), np.concatenate(dst))), shape=(n, n))
    seeds = idx[goal & free]
    out = np.full((h, w), np.inf)
    if len(seeds):
        d = dijkstra(g, directed=False, indices=seeds, min_only=True)
        out[free] = d
    return DistanceField(grid, out)
