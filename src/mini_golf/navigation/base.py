"""Small base moves sent straight to /stretch/cmd_vel (not through Nav2).

    turn_in_place(node, angle)   turn by angle (rad, CCW positive), then stop
    stop_base(node)              keep sending stop until the base has really stopped

Both use goal.py's /stretch/cmd_vel publisher (goal.setup(node) creates it) and
the robot's odometry pose. The base must be in navigation mode to move.
turn_in_place() tucks the club first if it is out (drive_guard).
"""
import math
import time

from geometry_msgs.msg import Twist
import hello_helpers.hello_misc as hm

from mini_golf.navigation import drive_guard, goal
from mini_golf.ros_utils import floor_pose

TURN_SPEED = 0.4               # rad/s, max speed for turn_in_place


def turn_in_place(node, angle, timeout=30.0):
    """Turn the base in place by angle (rad, CCW positive) using cmd_vel.
    Returns False (without turning) if the arm isn't safe to drive with."""
    if not hasattr(node, 'nav_cmd_vel'):
        goal.setup(node)
    if not drive_guard.require_safe_arm(node):
        return False
    node.switch_to_navigation_mode()
    time.sleep(1.0)

    (_, _, prev), _ = floor_pose(node)
    turned = 0.0
    start = time.time()
    while abs(angle - turned) > 0.05 and time.time() - start < timeout:
        (_, _, a), _ = floor_pose(node)
        turned += hm.angle_diff_rad(a, prev)
        prev = a
        err = angle - turned
        cmd = Twist()
        cmd.angular.z = math.copysign(min(TURN_SPEED, max(0.15, 1.5 * abs(err))), err)
        node.nav_cmd_vel.publish(cmd)
        time.sleep(0.05)
    stop_base(node)   # must fully stop before switching back to position mode
    return True


def stop_base(node):
    """Keep sending stop commands until the base has really stopped. After a
    Ctrl-C ROS is already shut down and nothing can be sent (R4: that raised a
    second error over the first); the driver stops the base by itself when
    velocity commands stop coming, so then this just returns."""
    for _ in range(20):                      # about 1 second of stop messages
        try:
            node.nav_cmd_vel.publish(Twist())
        except Exception as e:               # rclpy's context is gone (Ctrl-C)
            print(f'stop_base: ROS is shut down ({type(e).__name__}); the driver stops the base itself')
            return
        time.sleep(0.05)

    (px, py, pa), _ = floor_pose(node)
    start = time.time()
    while time.time() - start < 10.0:
        node.nav_cmd_vel.publish(Twist())
        time.sleep(0.3)
        (x, y, a), _ = floor_pose(node)
        if math.hypot(x - px, y - py) < 0.002 and abs(a - pa) < 0.002:
            node.get_logger().info('Base stopped')
            return
        px, py, pa = x, y, a
    node.get_logger().warn('Base still moving after 10 s!')
