"""A fake AMCL and map server for the simulator, for the real-course mode
(course.yaml use_map: true; sim_run.py --course).

    FakeAMCL(node).start()      publishes /map (latched) and /amcl_pose (latched, 2 Hz)

What it fakes:
  - /map: an OccupancyGrid of the room's walls only (MAP_RESOLUTION; the real
    WVH map has walls, not furniture: boxes and the pin lower the share of
    lidar points on walls, as on the robot);
  - AMCL's estimate: the true pose with the world's amcl_error (dx, dy, dyaw):
    the map frame is off by that, as after a wrong 2D Pose Estimate. FakeTF's
    map frame (fake_node.py) and the fake Nav2's goals (fake_nav.py) use the
    same error, so a wrong estimate drives the robot to the wrong place, as on
    the robot. amcl_std is the uncertainty it reports;
  - losing it later: world.amcl_events [(metres driven, (dx, dy, dyaw), (sx,
    sy, syaw))]: once the base has driven that far, the error (and uncertainty)
    becomes that (AMCL lost on the way, e.g. a featureless stretch);
  - 2D Pose Estimate: the simulated person, asked to set it (runner.Answerer),
    calls world.set_pose_estimate(), which clears the error.

N6 (localization re-checked before every stroke on the course) is tested with
it (tests/test_sim.py).
"""
import math
import threading
import time

import numpy as np

MAP_RESOLUTION = 0.05       # m
MAP_MARGIN = 0.5            # m of unknown space round the room
WALL_CELLS = 2              # wall thickness on the map
PUBLISH_PERIOD = 0.5        # s


def map_message(room, stamp):
    """An OccupancyGrid of the room's walls (0 free, 100 wall, -1 outside)."""
    from nav_msgs.msg import OccupancyGrid
    x0, x1, y0, y1 = room
    ox, oy = x0 - MAP_MARGIN, y0 - MAP_MARGIN
    w = int(math.ceil((x1 - x0 + 2 * MAP_MARGIN) / MAP_RESOLUTION))
    h = int(math.ceil((y1 - y0 + 2 * MAP_MARGIN) / MAP_RESOLUTION))
    grid = np.full((h, w), -1, np.int8)
    c0, c1 = int((x0 - ox) / MAP_RESOLUTION), int((x1 - ox) / MAP_RESOLUTION)
    r0, r1 = int((y0 - oy) / MAP_RESOLUTION), int((y1 - oy) / MAP_RESOLUTION)
    grid[r0:r1 + 1, c0:c1 + 1] = 100
    grid[r0 + WALL_CELLS:r1 + 1 - WALL_CELLS, c0 + WALL_CELLS:c1 + 1 - WALL_CELLS] = 0
    m = OccupancyGrid()
    m.header.frame_id = 'map'
    if stamp is not None:
        m.header.stamp = stamp
    m.info.resolution = MAP_RESOLUTION
    m.info.width, m.info.height = w, h
    m.info.origin.position.x, m.info.origin.position.y = ox, oy
    m.info.origin.orientation.w = 1.0
    m.data = grid.flatten().tolist()
    return m


def estimate(true_pose, error):
    """AMCL's (x, y, yaw) for the true pose with error (dx, dy, dyaw): the
    estimate is the true pose moved by the rigid transform error."""
    dx, dy, da = error
    x, y, a = true_pose
    c, s = math.cos(da), math.sin(da)
    return (c * x - s * y + dx, s * x + c * y + dy, a + da)


def to_world(map_pose, error):
    """The true (x, y, yaw) of a pose given in the (wrong) map frame."""
    dx, dy, da = error
    x, y, a = map_pose[0] - dx, map_pose[1] - dy, (map_pose[2] if len(map_pose) > 2 else 0.0)
    c, s = math.cos(-da), math.sin(-da)
    return (c * x - s * y, s * x + c * y, a - da)


def pose_message(pose, std, stamp):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    if stamp is not None:
        m.header.stamp = stamp
    m.pose.pose.position.x, m.pose.pose.position.y = pose[0], pose[1]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = std[0] ** 2, std[1] ** 2, std[2] ** 2
    m.pose.covariance = cov
    return m


class FakeAMCL:
    def __init__(self, node):
        self.node = node
        self.world = node.world
        self._stop = threading.Event()
        self._travel = 0.0
        self._last = None

    def start(self):
        n = self.node
        n.latched['/map'] = map_message(self.world.room, n.get_clock().now().to_msg())
        n.get_logger().info(f'sim amcl: map of the room {self.world.room}; estimate off by '
                            f'{tuple(round(v, 2) for v in self.world.amcl_error)}')
        self._publish()
        threading.Thread(target=self._loop, daemon=True).start()
        return self

    def stop(self):
        self._stop.set()

    def _publish(self):
        w = self.world
        base = tuple(w.snapshot()['base'])
        if self._last is not None:
            self._travel += math.dist(base[:2], self._last[:2])
        self._last = base
        for event in list(w.amcl_events):
            if self._travel >= event[0]:
                w.amcl_events.remove(event)
                w.amcl_error, w.amcl_std = tuple(event[1]), tuple(event[2])
                self.node.get_logger().info(f'sim amcl: lost after {self._travel:.1f} m driven: now '
                                            f'off by {tuple(round(v, 2) for v in w.amcl_error)}')
        msg = pose_message(estimate(base, w.amcl_error), w.amcl_std, self.node.get_clock().now().to_msg())
        self.node.latched['/amcl_pose'] = msg
        self.node._deliver('/amcl_pose', msg)

    def _loop(self):
        while not self._stop.is_set():
            time.sleep(PUBLISH_PERIOD)
            self._publish()
