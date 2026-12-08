"""A fake Nav2 for the simulator: the navigate_to_pose action, in process.

navigation/goal.py talks to Nav2 through rclpy's ActionClient. sim_run.py
(runner.run) swaps that class for client_factory(), which returns a
FakeNavClient for NavigateToPose (anything else gets the real ActionClient), so
scripts run unchanged. Like the real one:

  - goals are in the map frame (the sim's map = odom = the world, unless the
    fake AMCL's estimate is off: then the goal is where that map frame puts it);
  - it plans round the room's walls, the boxes and the pin, and round the
    golf ball only if the game marked it (navigation/ball_obstacle.py publishes
    /ball_obstacle; the lidar can't see the ball), keeping the base
    ROBOT_RADIUS + INFLATION_MARGIN off them (A* on a 5 cm grid);
  - it only moves the base while the driver is in navigation mode (the real
    driver ignores cmd_vel otherwise, and Nav2 gives up: here the goal aborts);
  - it stops within Nav2's goal tolerance, not on the goal: each goal ends up
    to FINAL_POS_ERROR / FINAL_YAW_ERROR off (config/nav2_params.yaml allows
    0.15 m / 0.25 rad), so code after it (N4) has real errors to correct;
  - it aborts if the goal itself is blocked or no path exists, and can be
    cancelled.

The world records 'base touched ball' if the base ever overlaps the ball
(World.check_base_contact): the rules don't allow it.
"""
import heapq
import math
import threading
import time
from types import SimpleNamespace

import numpy as np

from action_msgs.msg import GoalStatus

from mini_golf.devtools.sim.world import BALL_RADIUS
from mini_golf.robot_specs import ROBOT_RADIUS
from mini_golf.ros_utils import yaw_from_quaternion

CELL = 0.05                 # m, planning grid
INFLATION_MARGIN = 0.05     # m beyond the robot's radius
SPEED, TURN_SPEED = 0.3, 1.0    # m/s, rad/s
STEP_TIME = 0.05            # s per motion step
FINAL_POS_ERROR = 0.08      # m, how far off the goal it stops (at most)
FINAL_YAW_ERROR = 0.12      # rad
PIN_BASE_RADIUS = 0.0605    # m, the pin's widest radius (what the lidar sees)


def obstacles(snap, ball_marked=None):
    """[(x, y, radius)] circles the base must keep off, from a World snapshot,
    plus the marked ball (x, y) if any. Walls are handled by the grid's edges."""
    out = [(bx, by, br) for bx, by, br, _ in snap['boxes']]
    if snap['pin'] is not None:
        out.append((snap['pin'][0], snap['pin'][1], PIN_BASE_RADIUS))
    if ball_marked is not None:
        out.append((ball_marked[0], ball_marked[1], BALL_RADIUS))
    return out


def free_grid(snap, ball_marked=None, cell=CELL, margin=INFLATION_MARGIN):
    """(free bool array [row, col], origin (x0, y0)) for the base's centre."""
    x0, x1, y0, y1 = snap['room']
    nx, ny = int(math.ceil((x1 - x0) / cell)), int(math.ceil((y1 - y0) / cell))
    xs = x0 + (np.arange(nx) + 0.5) * cell
    ys = y0 + (np.arange(ny) + 0.5) * cell
    X, Y = np.meshgrid(xs, ys)
    keep = ROBOT_RADIUS + margin
    free = (X > x0 + keep) & (X < x1 - keep) & (Y > y0 + keep) & (Y < y1 - keep)
    for cx, cy, r in obstacles(snap, ball_marked):
        free &= np.hypot(X - cx, Y - cy) > r + keep
    return free, (x0, y0)


def plan(snap, start, goal, ball_marked=None, cell=CELL):
    """[(x, y), ...] from start to goal (8-connected A*), or None if the goal is
    blocked or can't be reached. A start inside an obstacle's margin is let out
    to the nearest free cell (the real planner would do the same)."""
    free, (x0, y0) = free_grid(snap, ball_marked, cell)
    rows, cols = free.shape

    def to_cell(p):
        return (min(max(int((p[1] - y0) / cell), 0), rows - 1), min(max(int((p[0] - x0) / cell), 0), cols - 1))

    def to_xy(rc):
        return (x0 + (rc[1] + 0.5) * cell, y0 + (rc[0] + 0.5) * cell)

    s, g = to_cell(start), to_cell(goal)
    if not free[g]:
        return None
    if not free[s]:
        fr = np.argwhere(free)
        if len(fr) == 0:
            return None
        s = tuple(fr[np.argmin(np.hypot(fr[:, 0] - s[0], fr[:, 1] - s[1]))])
    steps = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    best = {s: 0.0}
    came = {}
    heap = [(0.0, s)]
    while heap:
        _, c = heapq.heappop(heap)
        if c == g:
            path = [g]
            while path[-1] in came:
                path.append(came[path[-1]])
            cells = list(reversed(path))
            return [tuple(start)] + [to_xy(c) for c in _thin(cells, free)[1:-1]] + [tuple(goal)]
        for dr, dc, w in steps:
            n = (c[0] + dr, c[1] + dc)
            if not (0 <= n[0] < rows and 0 <= n[1] < cols) or not free[n]:
                continue
            cost = best[c] + w
            if cost < best.get(n, math.inf):
                best[n] = cost
                came[n] = c
                heapq.heappush(heap, (cost + math.hypot(n[0] - g[0], n[1] - g[1]), n))
    return None


def _thin(cells, free):
    """The path's cells with the ones a straight line can skip left out (the
    drive goes straight between those kept), so it doesn't zig-zag."""
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not _straight(cells[i], cells[j], free):
            j -= 1
        out.append(cells[j])
        i = j
    return out


def _straight(a, b, free):
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
    for f in np.linspace(0, 1, n + 1):
        if not free[int(round(a[0] + (b[0] - a[0]) * f)), int(round(a[1] + (b[1] - a[1]) * f))]:
            return False
    return True


class FakeGoalHandle:
    def __init__(self, nav, goal_xyyaw):
        self.accepted = True
        self.nav = nav
        self.result_future = _Future()
        self.cancelled = threading.Event()
        threading.Thread(target=nav._drive, args=(self, goal_xyyaw), daemon=True).start()

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancelled.set()
        return _Future(done=True)


class _Future:
    def __init__(self, value=None, done=False):
        self._value, self._done = value, done
        self._lock = threading.Lock()

    def set(self, value):
        with self._lock:
            self._value, self._done = value, True

    def done(self):
        return self._done

    def result(self):
        return self._value

    def add_done_callback(self, cb):
        threading.Thread(target=lambda: (self._wait(), cb(self)), daemon=True).start()

    def _wait(self):
        while not self._done:
            time.sleep(0.01)


class FakeNavClient:
    """Stands in for ActionClient(node, NavigateToPose, 'navigate_to_pose')."""

    def __init__(self, node, action_type=None, name='navigate_to_pose'):
        self.node = node
        self.rng = np.random.default_rng(7)
        node.fake_nav = self             # for tests: the goals and paths it drove
        self.goals, self.paths = [], []

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, msg, feedback_callback=None):
        p = msg.pose.pose
        goal = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        # the goal is in AMCL's map frame: where that really is (fake_amcl.py)
        from mini_golf.devtools.sim.fake_amcl import to_world
        goal = to_world(goal, getattr(self.node.world, 'amcl_error', (0.0, 0.0, 0.0)))
        self.goals.append(goal)
        return _Future(FakeGoalHandle(self, goal), done=True)

    def _ball_marked(self):
        """The ball's (x, y) if /ball_obstacle was published in the last second."""
        mark = getattr(self.node.world, 'ball_mark', None)
        if mark is None or time.time() - mark[1] > 1.0:
            return None
        return mark[0]

    def _drive(self, handle, goal):
        log = self.node.get_logger()
        w = self.node.world
        snap = w.snapshot()
        path = plan(snap, snap['base'][:2], goal[:2], self._ball_marked())
        if path is None:
            log.warn(f'sim nav2: no path to ({goal[0]:.2f}, {goal[1]:.2f}) (blocked or unreachable)')
            handle.result_future.set(SimpleNamespace(status=GoalStatus.STATUS_ABORTED, result=None))
            return
        self.paths.append(path)
        # where it really stops: within the tolerance, not on the goal
        a = self.rng.uniform(0, 2 * math.pi)
        r = self.rng.uniform(0.3, 1.0) * FINAL_POS_ERROR
        end = (goal[0] + r * math.cos(a), goal[1] + r * math.sin(a),
               goal[2] + self.rng.uniform(-1, 1) * FINAL_YAW_ERROR)
        waypoints = path[1:-1] + [end[:2]]
        status = GoalStatus.STATUS_SUCCEEDED
        for wp in waypoints:
            status = self._go(handle, w, wp, None)
            if status != GoalStatus.STATUS_SUCCEEDED:
                break
        if status == GoalStatus.STATUS_SUCCEEDED:
            status = self._go(handle, w, None, end[2])
        handle.result_future.set(SimpleNamespace(status=status, result=None))

    def _go(self, handle, w, xy, yaw):
        """Turn towards xy and drive to it (or turn to yaw). The status."""
        while True:
            if handle.cancelled.is_set():
                return GoalStatus.STATUS_CANCELED
            if getattr(self.node.mode, 'data', None) != 'navigation':
                self.node.get_logger().warn('sim nav2: the driver is not in navigation mode; aborting')
                return GoalStatus.STATUS_ABORTED
            with w.lock:
                x, y, a = w.base
                if xy is not None:
                    d = math.hypot(xy[0] - x, xy[1] - y)
                    if d < 1e-3:
                        return GoalStatus.STATUS_SUCCEEDED
                    want = math.atan2(xy[1] - y, xy[0] - x)
                else:
                    d, want = 0.0, yaw
                turn = math.atan2(math.sin(want - a), math.cos(want - a))
                if abs(turn) > 0.05:
                    a += math.copysign(min(abs(turn), TURN_SPEED * STEP_TIME), turn)
                elif xy is not None:
                    a = want
                    s = min(d, SPEED * STEP_TIME)
                    x, y = x + s * math.cos(a), y + s * math.sin(a)
                else:
                    w.base = [x, y, want]
                    return GoalStatus.STATUS_SUCCEEDED
                w.base = [x, y, a]
            time.sleep(STEP_TIME)


def client_factory(real):
    """An ActionClient replacement: FakeNavClient for NavigateToPose, else real."""
    def make(node, action_type, name, *args, **kwargs):
        if getattr(action_type, '__name__', '') == 'NavigateToPose':
            return FakeNavClient(node, action_type, name)
        return real(node, action_type, name, *args, **kwargs)
    return make
