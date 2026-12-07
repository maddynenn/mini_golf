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


def image_msg(array, encoding):
    """A sensor_msgs/Image of a numpy image (H x W x C, or H x W), without
    cv_bridge: on the robot, cv_bridge's cv2_to_imgmsg fails for 'bgr8'
    (KeyError: 16, a mismatch between its OpenCV and cv_bridge builds), which
    broke the tests and the simulator there (R3). Reading images
    (imgmsg_to_cv2) works there and is still used by the robot's code."""
    import numpy as np
    from sensor_msgs.msg import Image
    a = np.ascontiguousarray(array)
    msg = Image()
    msg.height, msg.width = int(a.shape[0]), int(a.shape[1])
    msg.encoding = encoding
    msg.is_bigendian = 0
    channels = 1 if a.ndim == 2 else int(a.shape[2])
    msg.step = int(a.shape[1] * channels * a.dtype.itemsize)
    msg.data = a.tobytes()
    return msg
