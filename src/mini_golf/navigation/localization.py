"""Is AMCL's map pose right? Checked before playing, since every position the
game uses (ball, target, where to stand) is in the map frame: with a wrong pose
the robot drives confidently to the wrong place, and as AMCL corrects itself on
the way the target moves too.

    ok, report = localization.check(node, spin)

Projects the current lidar scan onto the map and measures how much of it lands
on the map's walls, plus AMCL's own uncertainty. spin() is called while waiting
for messages (rclpy.spin_once for a plain node; time.sleep for a HelloNode,
which spins in its own thread). Used by scripts/check_localization.py and
game/play.py (before every stroke on the course).
"""
import math
import time

import cv2
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from mini_golf.robot_specs import LIDAR_X, LIDAR_YAW
from mini_golf.ros_utils import yaw_from_quaternion

# Furniture that isn't on the map lowers the wall fraction, so it never reaches
# 100% even when localized. Lost looks like single digits.
MIN_ON_WALL = 0.40        # fraction of lidar points within WALL_DIST of a map wall
WALL_DIST = 0.10          # m
MAX_STD_XY = 0.25         # m, AMCL position standard deviation
MAX_STD_YAW = math.radians(10)
MAX_RANGE = 8.0           # m, ignore lidar points further than this
SCAN_TOPIC = '/scan_filtered'   # robot's own body cut out
WARMUP = 0.5              # s, so the newest scan is used


def check(node, spin, timeout=10.0):
    """Return (ok, report lines)."""
    got = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    subs = [
        node.create_subscription(OccupancyGrid, '/map', lambda m: got.__setitem__('map', m), latched),
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m: got.__setitem__('amcl', m), latched),
        node.create_subscription(LaserScan, SCAN_TOPIC, lambda m: got.__setitem__('scan', m),
                                 qos_profile_sensor_data),
    ]
    try:
        start = time.time()
        while time.time() - start < timeout and not (
                time.time() - start >= WARMUP and 'map' in got and 'scan' in got and 'amcl' in got):
            spin()
        return _evaluate(got)
    finally:
        for s in subs:
            node.destroy_subscription(s)


def _evaluate(got):
    if 'map' not in got or 'scan' not in got:
        return False, ['No /map or lidar scan: is the navigation launch running?']
    if 'amcl' not in got:
        return False, ['No /amcl_pose: is AMCL running, and was the pose set in RViz?']
    m, scan, amcl = got['map'], got['scan'], got['amcl']
    # The lidar pose from AMCL's own estimate plus the fixed lidar mount (no TF
    # timing to get wrong; the robot is standing still when this runs).
    rx, ry = amcl.pose.pose.position.x, amcl.pose.pose.position.y
    ryaw = yaw_from_quaternion(amcl.pose.pose.orientation)
    lx, ly = rx + LIDAR_X * math.cos(ryaw), ry + LIDAR_X * math.sin(ryaw)
    yaw = ryaw + LIDAR_YAW

    grid = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
    wall_dist = cv2.distanceTransform((grid < 65).astype(np.uint8), cv2.DIST_L2, 5) * m.info.resolution
    d = []
    for i, r in enumerate(scan.ranges):
        if not scan.range_min <= r <= min(scan.range_max, MAX_RANGE):
            continue
        beam = yaw + scan.angle_min + i * scan.angle_increment
        c = int((lx + r * math.cos(beam) - m.info.origin.position.x) / m.info.resolution)
        row = int((ly + r * math.sin(beam) - m.info.origin.position.y) / m.info.resolution)
        if 0 <= c < m.info.width and 0 <= row < m.info.height:
            d.append(wall_dist[row, c])
    if not d:
        return False, ['No lidar points on the map']
    d = np.array(d)
    on_wall = float(np.mean(d < WALL_DIST))
    ok = on_wall >= MIN_ON_WALL
    report = [f'lidar points on map walls: {on_wall * 100:.0f}% (need {MIN_ON_WALL * 100:.0f}%), '
              f'median {np.median(d):.2f} m from a wall']

    cov = np.array(amcl.pose.covariance).reshape(6, 6)
    sx, sy, syaw = (math.sqrt(max(cov[0, 0], 0)), math.sqrt(max(cov[1, 1], 0)),
                    math.sqrt(max(cov[5, 5], 0)))
    report.append(f'AMCL pose ({rx:.2f}, {ry:.2f}, {ryaw:.2f}), uncertainty x {sx:.2f} m, '
                  f'y {sy:.2f} m, yaw {math.degrees(syaw):.0f} deg')
    ok = ok and max(sx, sy) <= MAX_STD_XY and syaw <= MAX_STD_YAW
    return ok, report
