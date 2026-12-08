"""Small helpers shared by the ROS code."""
import math
import os
import re
import time

# Log lines (info and debug only) that go to the file but not the terminal: they
# come many times a second while the robot moves or looks, and in R4 they
# scrolled the prompts (where to put the ball, did it touch the pin) out of
# sight. Warnings and errors always show.
QUIET = [re.compile(p) for p in (
    r'^move_to_pose: ',             # HelloNode, every goal (the head while tracking)
    r'^Moving( \(measured\))?: ',   # manipulation/arm.py, every arm move
    r'^find_ball: ',                # every blob the detector looks at
    r'^scan: looking at ',          # every head angle of a sweep
    r'^measure_ball: ball seen on ',
    r'^shot [2-9]: ',               # the planner's runner-up shots (shot 1 still shows)
    r"HelloNode\.",                 # HelloNode's mode-switch messages
)]


def is_quiet(msg):
    return any(p.search(msg) for p in QUIET)


class QuietLogger:
    """Wraps a node's logger: every line goes to path (with the time since the
    start); the QUIET info/debug lines don't go on to the terminal. Each level
    calls the real logger from its own line (rclpy keys a logger call by the
    calling line and refuses a different severity from the same line)."""

    def __init__(self, real, path):
        self._real = real
        self._t0 = time.time()
        self._file = None
        self.path = path

    def _write(self, level, msg):
        try:
            if self._file is None:
                os.makedirs(os.path.dirname(self.path), exist_ok=True)
                self._file = open(self.path, 'a', buffering=1)
            self._file.write(f'{time.time() - self._t0:9.3f} {level:5s} {msg}\n')
        except Exception:
            pass

    def info(self, msg, *a, **k):
        self._write('INFO', msg)
        if not is_quiet(str(msg)):
            return self._real.info(msg, *a, **k)

    def debug(self, msg, *a, **k):
        self._write('DEBUG', msg)
        if not is_quiet(str(msg)):
            return self._real.debug(msg, *a, **k)

    def warn(self, msg, *a, **k):
        self._write('WARN', msg)
        return self._real.warn(msg, *a, **k)

    def warning(self, msg, *a, **k):
        self._write('WARN', msg)
        return self._real.warning(msg, *a, **k)

    def error(self, msg, *a, **k):
        self._write('ERROR', msg)
        return self._real.error(msg, *a, **k)

    def fatal(self, msg, *a, **k):
        self._write('FATAL', msg)
        return self._real.fatal(msg, *a, **k)

    def __getattr__(self, name):
        return getattr(self._real, name)


def quiet_logs(node, name):
    """From now on node.get_logger() is a QuietLogger writing to
    output/logs/<time>_<name>.log. Returns it."""
    from mini_golf import paths
    q = QuietLogger(node.get_logger(), os.path.join(paths.LOGS_DIR, f'{time.strftime("%Y%m%d_%H%M%S")}_{name}.log'))
    node.get_logger = lambda: q
    return q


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


def floor_pose(node, frame='odom'):
    """([x, y, yaw], stamp) of base_link in frame, as HelloNode's
    get_robot_floor_pose_xya() but without its prints: that one prints the 4x4
    matrix, the timestamp and r0 to the terminal on every call, and the trace
    (5 Hz), the odometry driving and the approach call it all the time (R4: the
    terminal flooded and the prompts scrolled away). Other nodes (the
    simulator's) use their own get_robot_floor_pose_xya. Raises if TF has no
    transform (the HelloNode's version then fails too)."""
    try:
        import hello_helpers.hello_misc as hm
    except ImportError:
        hm = None
    own = getattr(type(node), 'get_robot_floor_pose_xya', None)
    stretch = None if hm is None else getattr(hm.HelloNode, 'get_robot_floor_pose_xya', None)
    if stretch is None or own is not stretch or not hasattr(node, 'tf2_buffer'):
        return node.get_robot_floor_pose_xya() if frame == 'odom' else node.get_robot_floor_pose_xya(frame)
    from rclpy.duration import Duration
    from rclpy.time import Time
    t = node.tf2_buffer.lookup_transform(frame, 'base_link', Time(), Duration(seconds=0.1))
    p = t.transform.translation
    return [p.x, p.y, yaw_from_quaternion(t.transform.rotation)], t.header.stamp


def run_node(name, fn, *args):
    """Start a HelloNode called name, run fn(node, *args), then shut ROS down.

    Returns fn's result. This is what every script in scripts/ uses to run on
    the robot (the HelloNode connects to the Stretch driver, TF, etc.). The
    node's logger is a QuietLogger: routine lines (QUIET) go to the run's log
    files but not the terminal.
    """
    import hello_helpers.hello_misc as hm
    import rclpy

    node = hm.HelloNode()
    hm.HelloNode.main(node, name, name, wait_for_first_pointcloud=False)
    quiet_logs(node, name)              # the chatter to a file, not the terminal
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
