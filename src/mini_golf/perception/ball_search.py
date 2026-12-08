"""Ball search: look around the room with the head camera until the ball is found.

ball_detector.find_ball() only sees what the camera is pointed at right now.
scan_for_ball() sweeps the head through a grid of pan/tilt poses (pan from
the robot's right, ~90 degrees, round to its left, not behind it; three tilts
cover near, mid and far floor), calling
find_ball() at each one. A hit is confirmed on a couple more frames before it
is trusted. If the whole sweep finds nothing, the base turns 90 degrees (to
see behind) and sweeps again.

Test it on its own with scripts/run_scan.py. From other code (after
ball_detector.setup(node) and navigation.goal.setup(node)):

    ball = ball_search.scan_for_ball(node)   # (x, y) in ball_detector.FLOOR_FRAME, or None

The head is left pointing at the ball.

Searching from a hint (P6), after a shot the tracker didn't see stop:

    hint = ball_search.hint_from_track(track)      # where it should be, and how sure
    r = ball_search.find_ball_from_hint(node, hint, frame)   # SearchResult(ball, how, ...)

  1. look at where it should have stopped, along the way from where it was
     last seen, and round it (search_points: what the camera can see from here,
     by range and the obstacle map's line of sight);
  2. if none of that is in view (behind an obstacle, or too far) and driving is
     allowed: drive to a viewing spot (navigation/viewpoint.py, N3), with the
     hint marked as the ball for Nav2 (it may be there), and look again;
  3. the full sweep (scan_for_ball, turning the base round);
  4. ask for help (put the ball where the robot can see it), then sweep again.
Test it with scripts/run_search.py.
"""
import math
import time
from collections import namedtuple

from mini_golf.navigation.base import turn_in_place
from mini_golf.perception import ball_detector

# --- Head sweep ---
PAN_MIN, PAN_MAX = -3.9, 1.5   # rad, joint_head_pan limits (stretch_description URDF)
SCAN_PAN_START = -1.6          # rad (~90 deg right): the sweep starts here, not at PAN_MIN
                               # (that is behind the robot); behind is seen after a base turn
PAN_STEP = 0.8                 # rad (~46 deg) max between pans; camera FOV ~69 deg, so views overlap
# Head camera is ~1.3 m up. Tilt -1.1 sees floor ~0.4-1.2 m away, -0.75 ~0.8-2.6 m,
# -0.45 ~1.4 m to the far wall.
TILTS = [-1.1, -0.75, -0.45]   # rad
SETTLE_TIME = 1.5              # s after each head move (camera shake, TF catching up).
                               # The sim runs slow: raise to ~4 if views look blurred/wrong.
FIRST_MOVE_TIME = 4.0          # s, the first move can be a big swing
FRAME_TIMEOUT = 3.0            # s to wait for a fresh camera frame

# --- Confirming a hit (rejects one-frame false positives) ---
CONFIRM_FRAMES = 3             # frames looked at in total, including the first hit
CONFIRM_HITS = 3               # how many of them must agree. All of them: with 2 of 3 a
                               # view holding the ball and a false blob (a robot part) let
                               # the false one win the vote and the robot lined up on it
CONFIRM_DIST = 0.15            # m, hits further apart than this don't agree

# --- Base turn when the sweep finds nothing ---
BASE_TURN = math.pi / 2        # rad, CCW
MAX_BASE_TURNS = 3             # 0 = head sweep only, never move the base; 3 = a full circle
                               # (the head can't see behind on the left: pan 1.5..2.4 rad)


def scan_for_ball(node, base_turns=None, exclude=()):
    """Sweep the head (and turn the base if needed, up to base_turns times, default
    MAX_BASE_TURNS). Return the ball's (x, y) or None. exclude: as find_ball()."""
    log = node.get_logger()
    base_turns = MAX_BASE_TURNS if base_turns is None else base_turns
    for turn in range(base_turns + 1):
        if turn > 0:
            log.info(f'scan: no ball found, turning the base {math.degrees(BASE_TURN):.0f} deg')
            turn_in_place(node, BASE_TURN)
        node.switch_to_position_mode()   # head moves are only honoured in position mode
        time.sleep(1.0)
        ball = _sweep_head(node, exclude)
        if ball is not None:
            log.info(f'scan: ball at ({ball[0]:.2f}, {ball[1]:.2f}) in {ball_detector.FLOOR_FRAME}')
            return ball
    log.warn('scan: ball not found anywhere')
    return None


def _sweep_head(node, exclude=()):
    """Visit every pan/tilt pose; return the first confirmed ball (x, y), or None."""
    log = node.get_logger()
    first = True
    for i, pan in enumerate(_pan_positions()):
        # Serpentine order (tilt up, then down at the next pan) keeps head moves short.
        tilts = TILTS if i % 2 == 0 else TILTS[::-1]
        for tilt in tilts:
            log.info(f'scan: looking at pan {pan:.2f}, tilt {tilt:.2f}')
            node.move_to_pose({'joint_head_pan': pan, 'joint_head_tilt': tilt}, blocking=True)
            time.sleep(FIRST_MOVE_TIME if first else SETTLE_TIME)
            first = False

            if not _fresh_frames(node):
                log.warn('scan: no fresh camera frame, skipping this view')
                continue
            ball = ball_detector.find_ball(node, exclude=exclude)
            if ball is None:
                continue
            ball = _confirm(node, ball, exclude)
            if ball is not None:
                return ball
            log.info('scan: hit not confirmed on later frames, ignoring it')
    return None


def _pan_positions():
    """Evenly spaced pans from SCAN_PAN_START (right of the robot) to PAN_MAX
    (left), at most PAN_STEP apart: the sweep goes right to left (pan is
    positive to the left)."""
    n = math.ceil((PAN_MAX - SCAN_PAN_START) / PAN_STEP)
    return [SCAN_PAN_START + k * (PAN_MAX - SCAN_PAN_START) / n for k in range(n + 1)]


def _fresh_frames(node, timeout=FRAME_TIMEOUT):
    """Drop the frames we have and wait for new ones taken after the head stopped."""
    return ball_detector.wait_for_fresh_frames(node, timeout)


def _confirm(node, first_hit, exclude=()):
    """Look at more frames; return the average position if enough agree, else None."""
    hits = [first_hit]
    for _ in range(CONFIRM_FRAMES - 1):
        if not _fresh_frames(node):
            continue
        p = ball_detector.find_ball(node, exclude=exclude)
        if p is not None and math.dist(p, first_hit) <= CONFIRM_DIST:
            hits.append(p)
    if len(hits) < CONFIRM_HITS:
        return None
    return (sum(p[0] for p in hits) / len(hits), sum(p[1] for p in hits) / len(hits))


# --- Searching from a hint (P6) ---

Hint = namedtuple('Hint', 'rest last_seen spread')
# rest: (x, y) where the ball should be (the tracker's predicted rest, or where
# it was seen stopping); last_seen: (x, y) or None; spread: m, how far from rest
# it may be.
SearchResult = namedtuple('SearchResult', 'ball how looked drove')
# ball: (x, y) or None; how: 'hint', 'viewpoint', 'sweep', 'help' or 'not found';
# looked: how many places were looked at; drove: the viewpoint driven to, or None.

MIN_SPREAD = 0.3            # m
SPREAD_PER_M = 0.3          # m of spread per m between the last sighting and the predicted rest
RING_POINTS = 6             # places looked at round the predicted rest
MAX_LOOK_RANGE = 3.5        # m: the camera finds the ball reliably up to ~3 m (R1: always in
                            # the open; the pin up to 3.5 m)
LOOK_FRAMES = 3             # frames per place, all must see it (as _confirm)


def hint_from_track(track):
    """A Hint from a tracker.Track: its predicted rest, its last sighting, and a
    spread that grows with how far the ball should have rolled out of sight."""
    unseen = math.dist(track.last_seen, track.predicted_rest) if track.points else 0.0
    return Hint(tuple(track.predicted_rest), tuple(track.last_seen) if track.points else None,
                max(MIN_SPREAD, SPREAD_PER_M * unseen))


def search_points(hint, ring=RING_POINTS):
    """Places to look at, most likely first: the predicted rest, along the way
    from the last sighting (half way), then a ring of radius spread round it."""
    pts = [tuple(hint.rest)]
    if hint.last_seen is not None and math.dist(hint.last_seen, hint.rest) > hint.spread:
        pts.append(((hint.rest[0] + hint.last_seen[0]) / 2, (hint.rest[1] + hint.last_seen[1]) / 2))
    for k in range(ring):
        a = 2 * math.pi * k / ring
        pts.append((hint.rest[0] + hint.spread * math.cos(a), hint.rest[1] + hint.spread * math.sin(a)))
    return pts


def visible(robot_xy, point, grid=None, max_range=MAX_LOOK_RANGE):
    """True if the camera can be expected to see the floor at point from robot_xy:
    in range, and (with an obstacle grid) a clear line of sight."""
    if math.dist(robot_xy, point) > max_range:
        return False
    if grid is None:
        return True
    from mini_golf.navigation.viewpoint import line_of_sight
    return line_of_sight(grid, robot_xy, point)


def _look_around(node, hint, frame, exclude, grid):
    """Look at the visible search points. (ball or None, how many looked at)."""
    from mini_golf.navigation import goal
    from mini_golf.perception import head
    pose = goal.world_pose(node, frame)
    robot_xy = (pose[0], pose[1]) if pose is not None else hint.rest
    looked = 0
    for p in search_points(hint):
        if not visible(robot_xy, p, grid):
            continue
        looked += 1
        head.look_at(node, (p[0], p[1], ball_detector.BALL_RADIUS), frame)
        m = ball_detector.measure_ball(node, frame=frame, n=LOOK_FRAMES, min_count=LOOK_FRAMES,
                                       exclude=exclude)
        if m is not None:
            return (m.x, m.y), looked
    return None, looked


def obstacle_grid(node, frame, seconds=1.5):
    """The obstacle map round the robot now (world.obstacles): the map's walls on
    the course, plus a few lidar scans. Needs goal.setup(node)."""
    from mini_golf.game import course
    from mini_golf.navigation import goal
    from mini_golf.world import obstacles
    pose = goal.world_pose(node, frame) or (0.0, 0.0, 0.0)
    om = obstacles.ObstacleMap(node, frame, use_map=course.USE_MAP, center=pose[:2])
    end = time.time() + seconds
    while time.time() < end:
        om.update()
        time.sleep(0.2)
    return om.snapshot()


def _drive_to(node, vp, hint, frame):
    """Drive to a viewpoint with the club tucked, keeping off where the ball may be."""
    from mini_golf.game import course
    from mini_golf.navigation import ball_obstacle, goal, odom_drive
    if course.uses_nav2():
        if not hasattr(node, 'ball_obstacle_pub'):
            ball_obstacle.setup(node)
        ball_obstacle.set(node, hint.rest)
        try:
            return goal.go_to(node, vp.x, vp.y, vp.yaw)
        finally:
            ball_obstacle.clear(node)
    return odom_drive.go_to(node, (vp.x, vp.y, vp.yaw), avoid=hint.rest)


def find_ball_from_hint(node, hint, frame, exclude=(), grid=None, drive=True, sweep=True,
                        ask=True, base_turns=None):
    """Find the ball starting from a Hint (positions in frame). grid: the obstacle
    map (default: built from the lidar now, if driving may be needed). drive:
    allow driving to a viewpoint; sweep: allow the full sweep (base_turns base
    turns); ask: ask a person for help at the end. Returns a SearchResult.
    Needs ball_detector.setup(node) and goal.setup(node)."""
    from mini_golf.game import course
    from mini_golf.navigation import goal, viewpoint
    log = node.get_logger()
    ball_detector.FLOOR_FRAME = frame
    node.switch_to_position_mode()
    looked_total, drove = 0, None
    log.info(f'search: ball expected at ({hint.rest[0]:.2f}, {hint.rest[1]:.2f}) +- {hint.spread:.2f} m')
    if drive and grid is None:
        grid = obstacle_grid(node, frame)
    ball, looked = _look_around(node, hint, frame, exclude, grid)
    looked_total += looked
    if ball is not None:
        return SearchResult(ball, 'hint', looked_total, None)
    if looked == 0 and drive:
        pose = goal.world_pose(node, frame)
        vp = None if pose is None or grid is None else viewpoint.choose_viewpoint(
            grid, hint.rest, pose, hint.last_seen, straight_path=not course.uses_nav2())
        if vp is None:
            log.warn('search: no viewing spot sees where the ball should be')
        elif vp.reason != 'already in view from here':
            log.info(f'search: out of view from here; driving to ({vp.x:.2f}, {vp.y:.2f}) to look')
            if _drive_to(node, vp, hint, frame):
                drove = (vp.x, vp.y, vp.yaw)
                node.switch_to_position_mode()
                ball, looked = _look_around(node, hint, frame, exclude, grid)
                looked_total += looked
                if ball is not None:
                    return SearchResult(ball, 'viewpoint', looked_total, drove)
            else:
                log.warn('search: could not drive to the viewing spot')
    if sweep:
        log.info('search: not near the hint; sweeping')
        ball = scan_for_ball(node, base_turns, exclude)
        if ball is not None:
            return SearchResult(ball, 'sweep', looked_total, drove)
    if ask:
        from mini_golf.game import help
        answer = help.ask_for_help(node, f'ball not found (expected near ({hint.rest[0]:.2f}, '
                                         f'{hint.rest[1]:.2f})): put it where the robot can see it '
                                         'and press Enter (or type s to stop)')
        if answer is not None and answer != 's':
            ball = scan_for_ball(node, 0, exclude)
            if ball is not None:
                return SearchResult(ball, 'help', looked_total, drove)
    return SearchResult(None, 'not found', looked_total, drove)
