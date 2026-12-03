"""Small helpers shared by the ROS code."""
import math
import time


def yaw_from_quaternion(q):
    """Yaw (rad) of a quaternion (anything with x, y, z, w)."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def set_quaternion_yaw(q, yaw):
    """Set quaternion message q to a pure rotation of yaw (rad) about z."""
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)


def wait_for(future, timeout):
    """Wait for a future completed by another thread's executor.

    Returns the result, or None if it isn't done within timeout seconds.
    """
    end = time.time() + timeout
    while not future.done():
        if time.time() > end:
            return None
        time.sleep(0.05)
    return future.result()


def run_node(name, fn, *args):
    """Start a HelloNode called name, run fn(node, *args), then shut ROS down.

    Returns fn's result. This is what every script in scripts/ uses to run on
    the robot (the HelloNode connects to the Stretch driver, TF, etc.).
    """
    import hello_helpers.hello_misc as hm
    import rclpy

    node = hm.HelloNode()
    hm.HelloNode.main(node, name, name, wait_for_first_pointcloud=False)
    result = fn(node, *args)
    rclpy.shutdown()
    return result
