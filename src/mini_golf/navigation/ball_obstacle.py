"""Tell Nav2 where the golf ball is, so it drives around it instead of over it.

The ball is too low for the lidar (0.17 m up) and below the camera point
cloud's min_obstacle_height (0.2 m), so Nav2 can't see it and will happily plan
straight through it. Instead, the detected ball position is published as a
small point cloud on /ball_obstacle, which both costmaps' obstacle_layer read
(config/nav2_params.yaml). Inflation then keeps the robot's centre at least its
radius (0.27 m) from the ball.

    ball_obstacle.setup(node)
    ball_obstacle.set(node, (x, y))   # map frame; republished twice a second
    ...
    ball_obstacle.clear(node)         # stop publishing (the lidar clears the cell)

The costmaps need a moment to pick it up: set() waits SETTLE_TIME before returning.
"""
import math
import time

from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

TOPIC = '/ball_obstacle'
FRAME = 'map'
RATE = 2.0             # Hz
POINT_HEIGHT = 0.03    # m, inside the obstacle layer's height window
SPREAD = 0.03          # m, points around the centre so it marks the ball's cells
SETTLE_TIME = 1.5      # s, for both costmaps to update (local 5 Hz, global ~1 Hz)


def setup(node):
    node.ball_obstacle_pub = node.create_publisher(PointCloud2, TOPIC, 10)
    node.ball_obstacle_xy = None
    node.ball_obstacle_timer = node.create_timer(1.0 / RATE, lambda: _publish(node))


def set(node, ball_xy):
    """Start publishing the ball at ball_xy (map frame) and let the costmaps catch up."""
    node.ball_obstacle_xy = (float(ball_xy[0]), float(ball_xy[1]))
    node.get_logger().info(f'ball_obstacle: telling Nav2 the ball is at '
                           f'({ball_xy[0]:.2f}, {ball_xy[1]:.2f})')
    _publish(node)
    time.sleep(SETTLE_TIME)


def clear(node):
    node.ball_obstacle_xy = None


def points(ball_xy):
    """The centre plus a ring of 8 points SPREAD around it, at POINT_HEIGHT."""
    x, y = ball_xy
    pts = [(x, y, POINT_HEIGHT)]
    for k in range(8):
        a = k * math.pi / 4
        pts.append((x + SPREAD * math.cos(a), y + SPREAD * math.sin(a), POINT_HEIGHT))
    return pts


def _publish(node):
    if node.ball_obstacle_xy is None:
        return
    header = Header(frame_id=FRAME, stamp=node.get_clock().now().to_msg())
    node.ball_obstacle_pub.publish(point_cloud2.create_cloud_xyz32(header, points(node.ball_obstacle_xy)))
