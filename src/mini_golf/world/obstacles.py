"""The obstacle map: the map's walls (real course) plus what the lidar has seen,
in the world frame (map, or odom in the test room).

    ObstacleGrid                 the grid and its queries, no ROS:
        is_free(x, y, clearance)         nothing within clearance of (x, y)
        distance_to_obstacle(x, y)       m to the nearest obstacle
        segment_clear(a, b, radius)      a straight path of width 2 radius is free
        ray_cast(start, angle, max_range)  first obstacle along a ray (distance, point, normal)
        add_points(points, now)          mark lidar returns
        clear_rays(origin, points)       free the cells the beams passed through
        ignore_disc(x, y, r)             leave something (the pin) out of the obstacles
        crop(center, size)               a smaller copy around a point (for pictures)
    ObstacleMap(node, frame)     keeps a grid up to date from /map and /scan_filtered
    draw(grid, ...)              a picture of the grid

Two layers: static (the map, never cleared) and seen (lidar marks, each with the
time it was last seen). A seen mark is cleared when a later beam passes through
it, or after SEEN_MAX_AGE without being seen again, so a person walking past
doesn't stay an obstacle. Distances use a distance transform, recomputed when
the grid changes. All obstacles are taller than the lidar (17 cm), so the lidar
sees them all; the ball is too low to be marked.
"""
import math
import time

import cv2
import numpy as np

RESOLUTION = 0.05           # m per cell
TEST_ROOM_SIZE = 20.0       # m, the grid around the start in the test room (no map)
SEEN_MAX_AGE = 120.0        # s, lidar marks not seen again for this long are dropped
MAX_MARK_RANGE = 5.0        # m, lidar returns further away aren't marked (too sparse)
MAP_OCCUPIED = 65           # map cells at or above this are walls (as nav2's map_server)
UPDATE_PERIOD = 0.5         # s between lidar updates in ObstacleMap


class ObstacleGrid:
    def __init__(self, origin, resolution, width, height, static=None):
        """origin: world (x, y) of cell (0, 0)'s corner; width, height in cells.
        static: bool array (height x width) of map walls, or None."""
        self.origin = (float(origin[0]), float(origin[1]))
        self.resolution = float(resolution)
        self.width, self.height = int(width), int(height)
        self.static = np.zeros((self.height, self.width), bool) if static is None else static.astype(bool)
        self.seen_time = np.full((self.height, self.width), -np.inf)
        self.ignored = []
        self._dist = None
        self._grad_of = None

    @classmethod
    def empty(cls, center, size=TEST_ROOM_SIZE, resolution=RESOLUTION):
        n = int(round(size / resolution))
        return cls((center[0] - size / 2, center[1] - size / 2), resolution, n, n)

    @classmethod
    def from_occupancy(cls, data, width, height, resolution, origin):
        """From a nav_msgs/OccupancyGrid's fields (data row-major, -1 = unknown)."""
        grid = np.array(data, np.int16).reshape(height, width)
        return cls(origin, resolution, width, height, static=grid >= MAP_OCCUPIED)

    def crop(self, center, size):
        """A copy of the square of side size (m) around center (for pictures)."""
        half = int(round(size / 2 / self.resolution))
        c, r = self.to_cell(*center)
        c0, c1 = max(0, c - half), min(self.width, c + half)
        r0, r1 = max(0, r - half), min(self.height, r + half)
        g = ObstacleGrid(self.to_world(c0, r0), self.resolution, c1 - c0, r1 - r0,
                         self.static[r0:r1, c0:c1].copy())
        g.origin = (self.origin[0] + c0 * self.resolution, self.origin[1] + r0 * self.resolution)
        g.seen_time = self.seen_time[r0:r1, c0:c1].copy()
        g.ignored = list(self.ignored)
        return g

    def copy(self):
        g = ObstacleGrid(self.origin, self.resolution, self.width, self.height, self.static.copy())
        g.seen_time = self.seen_time.copy()
        g.ignored = list(self.ignored)
        return g

    # --- cells ---

    def to_cell(self, x, y):
        """(col, row) of world (x, y); may be outside the grid."""
        return (int(math.floor((x - self.origin[0]) / self.resolution)),
                int(math.floor((y - self.origin[1]) / self.resolution)))

    def to_world(self, col, row):
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def inside(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height

    def _cells(self, points):
        p = np.asarray(points, float).reshape(-1, 2)
        cols = np.floor((p[:, 0] - self.origin[0]) / self.resolution).astype(int)
        rows = np.floor((p[:, 1] - self.origin[1]) / self.resolution).astype(int)
        ok = (cols >= 0) & (cols < self.width) & (rows >= 0) & (rows < self.height)
        return cols[ok], rows[ok]

    # --- updating ---

    def add_points(self, points, now):
        """Mark lidar returns [(x, y), ...] as seen obstacles at time now."""
        cols, rows = self._cells(points)
        if len(cols):
            self.seen_time[rows, cols] = now
            self._dist = None

    def clear_rays(self, origin, points, keep_end=True):
        """Clear seen marks along the beams from origin to each point (the beam
        passed through, so nothing is there), except the end cell if keep_end."""
        p = np.asarray(points, float).reshape(-1, 2)
        if not len(p):
            return
        d = np.hypot(p[:, 0] - origin[0], p[:, 1] - origin[1])
        n = int(np.ceil(d.max() / (self.resolution / 2))) + 1
        f = np.linspace(0, 1, n)[None, :]
        stop = 1 - (self.resolution / np.maximum(d, 1e-6))[:, None] if keep_end else 1.0
        f = np.where(f < stop, f, np.nan)
        xs = origin[0] + (p[:, 0:1] - origin[0]) * f
        ys = origin[1] + (p[:, 1:2] - origin[1]) * f
        ok = np.isfinite(xs)
        cols, rows = self._cells(np.stack([xs[ok], ys[ok]], axis=1))
        if len(cols):
            changed = np.isfinite(self.seen_time[rows, cols]).any()
            self.seen_time[rows, cols] = -np.inf
            if changed:
                self._dist = None

    def forget_old(self, now, max_age=SEEN_MAX_AGE):
        old = self.seen_time < now - max_age
        if np.isfinite(self.seen_time[old]).any():
            self.seen_time[old] = -np.inf
            self._dist = None

    def ignore_disc(self, x, y, radius):
        """Leave the disc out of the obstacles (e.g. the pin: an obstacle for the
        robot, but the goal for the ball)."""
        self.ignored.append((float(x), float(y), float(radius)))
        self._dist = None

    def clear_ignored(self):
        self.ignored = []
        self._dist = None

    # --- queries ---

    def occupied(self):
        """bool array (rows = y, cols = x) of obstacles."""
        occ = self.static | np.isfinite(self.seen_time)
        if self.ignored:
            rows, cols = np.mgrid[0:self.height, 0:self.width]
            cx = self.origin[0] + (cols + 0.5) * self.resolution
            cy = self.origin[1] + (rows + 0.5) * self.resolution
            for x, y, r in self.ignored:
                occ &= np.hypot(cx - x, cy - y) > r
        return occ

    def distance_field(self):
        """m from each cell's centre to the nearest obstacle (cached)."""
        if self._dist is None:
            free = (~self.occupied()).astype(np.uint8)
            self._dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * self.resolution
        return self._dist

    def distance_to_obstacle(self, x, y):
        """m to the nearest obstacle; outside the grid counts as free (big distance)."""
        col, row = self.to_cell(x, y)
        if not self.inside(col, row):
            return float('inf')
        return float(self.distance_field()[row, col])

    def is_free(self, x, y, clearance=0.0):
        return self.distance_to_obstacle(x, y) >= clearance + self.resolution / 2

    def segment_clear(self, a, b, radius=0.0):
        """True if every point on the segment a-b is at least radius from obstacles."""
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(2, int(math.ceil(d / (self.resolution / 2))) + 1)
        for f in np.linspace(0, 1, n):
            if not self.is_free(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, radius):
                return False
        return True

    def gradient(self):
        """(d/dy, d/dx) of the distance field (cached with it)."""
        dist = self.distance_field()
        if getattr(self, '_grad_of', None) is not dist:
            self._grad = np.gradient(dist)
            self._grad_of = dist
        return self._grad

    def normal(self, x, y):
        """Unit vector pointing away from the nearest obstacle at (x, y) (the
        distance field's gradient), or None outside the grid or where it is flat."""
        col, row = self.to_cell(x, y)
        if not self.inside(col, row):
            return None
        gy, gx = (float(g[row, col]) for g in self.gradient())
        n = math.hypot(gx, gy)
        return None if n < 1e-9 else (gx / n, gy / n)

    def ray_cast(self, start, angle, max_range=10.0, radius=0.0):
        """(distance, point, normal) for a disc of radius moving from start along
        angle: the last free point before it touches an obstacle, and the
        obstacle's normal there; or (max_range, end, None) if nothing is hit."""
        dx, dy = math.cos(angle), math.sin(angle)
        step = self.resolution / 2
        s = last_free = 0.0
        while s < max_range:
            x, y = start[0] + dx * s, start[1] + dy * s
            clear = self.distance_to_obstacle(x, y) - radius
            if clear < step:
                px, py = start[0] + dx * last_free, start[1] + dy * last_free
                return last_free, (px, py), self.normal(px, py)
            last_free = s
            s += max(step, clear - step)
        return max_range, (start[0] + dx * max_range, start[1] + dy * max_range), None

    def counts(self):
        return {'static': int(self.static.sum()), 'seen': int(np.isfinite(self.seen_time).sum())}


def draw(grid, robot=None, points=(), scale=4, extra=None):
    """BGR picture (y up): walls black, lidar marks dark red, free white; robot
    pose (x, y, yaw) as a blue disc and line; points as green dots. extra(img,
    to_px) can draw more (to_px(x, y) -> pixel)."""
    img = np.full((grid.height, grid.width, 3), 255, np.uint8)
    img[np.isfinite(grid.seen_time)] = (40, 40, 170)
    img[grid.static] = (0, 0, 0)
    img = cv2.resize(img[::-1], (grid.width * scale, grid.height * scale), interpolation=cv2.INTER_NEAREST)

    def to_px(x, y):
        c = (x - grid.origin[0]) / grid.resolution * scale
        r = grid.height * scale - (y - grid.origin[1]) / grid.resolution * scale
        return int(round(c)), int(round(r))
    for x, y in points:
        cv2.circle(img, to_px(x, y), 3, (0, 160, 0), -1)
    if robot is not None:
        x, y, a = robot
        p = to_px(x, y)
        cv2.circle(img, p, int(0.27 / grid.resolution * scale), (200, 120, 0), 2)
        cv2.line(img, p, to_px(x + 0.4 * math.cos(a), y + 0.4 * math.sin(a)), (200, 120, 0), 2)
    if extra is not None:
        extra(img, to_px)
    return img


# --- With ROS ---

class ObstacleMap:
    """Keeps an ObstacleGrid up to date in frame from /map (if use_map) and the
    lidar (/scan_filtered, via goal.setup's node.nav_scan subscription).

        om = ObstacleMap(node, 'odom', use_map=False, center=(x, y))
        om.update()        # fold in the latest scan (or om.start() for a timer)
        grid = om.snapshot()
    """

    def __init__(self, node, frame, use_map=False, center=(0.0, 0.0), wait=5.0):
        self.node, self.frame = node, frame
        self.grid = None
        if use_map:
            self.grid = self._from_map(wait)
        if self.grid is None:
            self.grid = ObstacleGrid.empty(center)
        self._last_scan = None

    def _from_map(self, wait):
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        got = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        sub = self.node.create_subscription(OccupancyGrid, '/map', lambda m: got.setdefault('m', m), qos)
        end = time.time() + wait
        while 'm' not in got and time.time() < end:
            time.sleep(0.05)
        self.node.destroy_subscription(sub)
        if 'm' not in got:
            self.node.get_logger().warn('obstacles: no /map; starting from an empty grid')
            return None
        m = got['m']
        o = m.info.origin.position
        return ObstacleGrid.from_occupancy(m.data, m.info.width, m.info.height, m.info.resolution,
                                           (o.x, o.y))

    def update(self):
        """Fold the latest lidar scan into the grid. False if there was no new scan."""
        from mini_golf.perception import target_detector
        scan = getattr(self.node, 'nav_scan', None)
        if scan is None or scan is self._last_scan:
            return False
        self._last_scan = scan
        pts, lidar_xy, _ = target_detector.lidar_points(self.node, self.frame)
        if pts is None:
            return False
        pts = [p for p in pts if math.hypot(p[0] - lidar_xy[0], p[1] - lidar_xy[1]) <= MAX_MARK_RANGE]
        now = time.time()
        self.grid.clear_rays(lidar_xy, pts)
        self.grid.add_points(pts, now)
        self.grid.forget_old(now)
        return True

    def start(self, period=UPDATE_PERIOD):
        """Update on a timer (the node must be spinning, as a HelloNode is)."""
        self.timer = self.node.create_timer(period, self.update)

    def snapshot(self):
        return self.grid.copy()
