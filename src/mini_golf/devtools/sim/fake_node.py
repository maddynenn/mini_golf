"""FakeHelloNode: the parts of hello_helpers' HelloNode the scripts use, on a
simulated World, with the head camera and lidar from sensors.py.

It is a real rclpy Node (so code like goal.setup can make action clients), but
subscriptions, publishers and timers are in memory: nothing is published to
ROS. Camera frames (15 Hz), lidar scans (10 Hz) and joint states are delivered
to the subscription callbacks, and TF comes from fake_node.FakeTF.

Like the real driver:
- one goal at a time: a new goal makes a running blocking move_to_pose return
  early (the old motion carries on), and a goal within 0.2 s of a running one
  is rejected;
- joints only move in position mode; cmd_vel only moves the base in
  navigation mode;
- move_to_pose goals may be a position or (position, velocity[, acceleration]);
  translate_mobile_base / rotate_mobile_base are relative base moves.

The club in the gripper hits the ball when its head (club.club_head_at_impact:
config/club.yaml if measured, else the hand formula; turned about the wrist by the
wrist yaw) sweeps through the ball's position while low enough.
"""
import collections
import math
import sys
import threading
import time
from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, LaserScan

from mini_golf.devtools.sim import robot_model as rm
from mini_golf.devtools.sim import sensors
from mini_golf.manipulation import club
from mini_golf.ros_utils import image_msg
from mini_golf.robot_specs import ARM_END_OUT_AT_NO_EXTENSION, CLUB_DROP, GRIPPER_TIP_ABOVE_LIFT

PHYSICS_RATE = 100.0        # Hz
CAMERA_FPS = 15.0
SCAN_RATE = 10.0
JOINT_TOLERANCE = 0.005
GOAL_REJECT_TIME = 0.2      # s, as the driver
LIMITS = {'wrist_extension': (0.0, 0.52), 'joint_lift': (0.0, 1.1), 'joint_wrist_yaw': (-1.75, 4.0),
          'joint_head_pan': (-3.9, 1.5), 'joint_head_tilt': (-1.53, 0.79)}
TOPICS = ['/camera/color/image_raw', '/camera/aligned_depth_to_color/image_raw',
          '/camera/color/camera_info', '/camera/depth/camera_info', '/scan', '/scan_filtered',
          '/stretch/joint_states', '/stretch/cmd_vel']


class SimLogger:
    """Prints like a ROS logger and remembers the last warning (prompts are warnings).

    Like rclpy's logger, it remembers every line of code that logs and raises
    ValueError('Logger severity cannot be changed between calls.') if the same
    line logs at a different level: the robot's logger does that, and a log
    wrapper that sent every level through one line crashed every R3 run."""

    def __init__(self, name):
        self.name = name
        self.last_warn = ''
        self.lines = []
        self.hooks = []
        self.callers = {}

    def _check(self, level):
        f = sys._getframe(2)                     # the line that called info/warn/...
        key = (f.f_code.co_filename, f.f_lineno, f.f_lasti)
        if self.callers.setdefault(key, level) != level:
            raise ValueError('Logger severity cannot be changed between calls.')

    def _log(self, level, msg):
        line = f'[{level}] [{self.name}]: {msg}'
        self.lines.append((level, str(msg)))
        print(line, flush=True)
        for hook in self.hooks:
            hook(level, str(msg))

    def info(self, msg, *a, **k):
        self._check('INFO')
        self._log('INFO', msg)

    def warn(self, msg, *a, **k):
        self._check('WARN')
        self.last_warn = str(msg)
        self._log('WARN', msg)

    def warning(self, msg, *a, **k):
        self._check('WARN')
        self.last_warn = str(msg)
        self._log('WARN', msg)

    def error(self, msg, *a, **k):
        self._check('ERROR')
        self._log('ERROR', msg)

    def fatal(self, msg, *a, **k):
        self._check('FATAL')
        self._log('FATAL', msg)

    def debug(self, msg, *a, **k):
        self._check('DEBUG')


class FakePublisher:
    def __init__(self, node, topic):
        self.node, self.topic = node, topic

    def publish(self, msg):
        if self.topic in ('/stretch/cmd_vel', '/cmd_vel'):
            w = self.node.world
            with w.lock:
                w.cmd_vel = (msg.linear.x, msg.angular.z)
                w.cmd_vel_time = time.time()
        if self.topic == '/ball_obstacle':        # navigation/ball_obstacle.py, for the fake Nav2
            from sensor_msgs_py import point_cloud2
            pts = [(p[0], p[1]) for p in point_cloud2.read_points(msg, field_names=('x', 'y'))]
            w = self.node.world
            w.ball_mark = ((sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)),
                           time.time()) if pts else None
        self.node.published.append((self.topic, msg))
        for cb in list(self.node.subs.get(self.topic, [])):
            cb(msg)


class FakeTF:
    """lookup_transform between the fake's frames: map = odom (the world),
    base_link, the head links, the camera optical frames, the laser, and the arm
    links and markers the ball detector's robot-body mask uses (from the joints
    now; the arm is still while the camera looks).

    Like a real TF buffer it answers for a given time: the physics loop records
    the head and base every tick (HISTORY s are kept), and a lookup with a
    non-zero time uses the state nearest to it; Time() = the latest."""

    HISTORY = 3.0
    ARM_FRAMES = set(rm.arm_frames(rm.STOWED, GRIPPER_TIP_ABOVE_LIFT))

    def __init__(self, node):
        self.node = node
        self.history = collections.deque()          # (ros ns, pan, tilt, base)

    def record(self):
        n = self.node
        now = n.get_clock().now().nanoseconds
        with n.lock:
            state = (now, n.joints['joint_head_pan'], n.joints['joint_head_tilt'])
        self.history.append(state + (tuple(n.world.snapshot()['base']),))
        while self.history and self.history[0][0] < now - self.HISTORY * 1e9:
            self.history.popleft()

    def state_at(self, ns):
        if ns and self.history:
            best = min(self.history, key=lambda s: abs(s[0] - ns))
            return best[1], best[2], best[3]
        n = self.node
        return n.joints['joint_head_pan'], n.joints['joint_head_tilt'], tuple(n.world.snapshot()['base'])

    def world_from(self, frame, state=None):
        pan, tilt, base_pose = state if state is not None else self.state_at(0)
        if frame == 'map':
            # AMCL's map frame, off by the world's amcl_error (devtools/sim/fake_amcl.py)
            dx, dy, da = getattr(self.node.world, 'amcl_error', (0.0, 0.0, 0.0))
            return rm.np.linalg.inv(rm.pose_matrix(dx, dy, da))
        if frame == 'odom':
            return rm.np.eye(4)
        base = rm.pose_matrix(*base_pose)
        if frame in ('base_link', 'base_footprint'):
            return base
        if frame == 'laser':
            return base @ rm.LASER
        if frame in self.ARM_FRAMES:
            with self.node.lock:
                joints = dict(self.node.joints)
            return base @ rm.arm_frames(joints, GRIPPER_TIP_ABOVE_LIFT)[frame]
        head = rm.head_frames(pan, tilt)
        if frame in ('camera_depth_optical_frame', 'camera_aligned_depth_to_color_frame'):
            frame = 'camera_color_optical_frame'
        if frame in head:
            return base @ head[frame]
        raise LookupError(f'sim TF: unknown frame {frame!r}')

    def lookup_transform(self, target, source, time_=None, timeout=None):
        ns = getattr(time_, 'nanoseconds', 0) if time_ is not None else 0
        state = self.state_at(ns)
        m = rm.np.linalg.inv(self.world_from(target, state)) @ self.world_from(source, state)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = target, source
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = m[:3, 3]
        qw = math.sqrt(max(0.0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
        if qw > 1e-6:
            qx = (m[2, 1] - m[1, 2]) / (4 * qw)
            qy = (m[0, 2] - m[2, 0]) / (4 * qw)
            qz = (m[1, 0] - m[0, 1]) / (4 * qw)
        else:                                    # 180 degree rotation
            qx = math.sqrt(max(0.0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2
            qy = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2, m[0, 1] + m[1, 0])
            qz = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2, m[0, 2] + m[2, 0])
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        return t


class FakeHelloNode(Node):
    def __init__(self, world, seed=0, camera=True):
        self.world = world
        self.published = []           # set before Node.__init__, which makes a publisher
        self.subs = {}
        self.latched = {}             # topic -> last message, delivered to new subscribers
        super().__init__('sim_hello_node')
        self.joints = dict(rm.STOWED)
        self.velocity = {j: 0.0 for j in rm.JOINTS}
        self.targets, self.speeds = {}, {}
        self.base_moves = []                      # pending [kind, remaining] relative base moves
        self.mode = SimpleNamespace(data='position')
        self.tf2_buffer = FakeTF(self)
        self._logger = SimLogger('sim')
        self.goal_id = 0
        self.last_goal_time = -1e9
        self.dryrun = False
        self.lock = threading.RLock()
        self._stop = threading.Event()
        self._rng = rm.np.random.default_rng(seed)
        self._threads = [threading.Thread(target=self._physics, daemon=True),
                         threading.Thread(target=self._scans, daemon=True)]
        if camera:
            self._threads.append(threading.Thread(target=self._camera, daemon=True))
        for th in self._threads:
            th.start()

    # --- what scripts call ---

    def get_logger(self):
        return self._logger

    def create_subscription(self, msg_type, topic, callback, qos=None, **kwargs):
        self.subs.setdefault(topic, []).append(callback)
        if topic in self.latched:                # transient-local: the last message at once
            callback(self.latched[topic])
        return SimpleNamespace(topic=topic, callback=callback)

    def destroy_subscription(self, sub):
        cbs = self.subs.get(sub.topic, [])
        if sub.callback in cbs:
            cbs.remove(sub.callback)
        return True

    def create_publisher(self, msg_type, topic, qos=None, **kwargs):
        return FakePublisher(self, topic)

    def create_timer(self, period, callback, **kwargs):
        def loop():
            while not self._stop.is_set():
                time.sleep(period)
                callback()
        th = threading.Thread(target=loop, daemon=True)
        th.start()
        return SimpleNamespace(cancel=lambda: None)

    def get_topic_names_and_types(self, *a, **k):
        return [(t, []) for t in TOPICS + list(self.latched)]

    @property
    def joint_state(self):
        with self.lock:
            return SimpleNamespace(name=list(rm.JOINTS), position=[self.joints[j] for j in rm.JOINTS],
                                   velocity=[self.velocity[j] for j in rm.JOINTS])

    def get_robot_floor_pose_xya(self, floor_frame='odom'):
        x, y, a = self.world.snapshot()['base']
        return [x, y, a], self.get_clock().now()

    def switch_to_position_mode(self):
        self._set_mode('position')

    def switch_to_navigation_mode(self):
        self._set_mode('navigation')

    def switch_to_trajectory_mode(self):
        self._set_mode('trajectory')

    def _set_mode(self, mode):
        with self.lock:
            self.mode = SimpleNamespace(data=mode)

    def home_the_robot(self):
        self._get_logger_info('sim: homing')
        self._set_all(rm.STOWED)

    def stow_the_robot(self):
        self._set_all(rm.STOWED)

    def stop_the_robot(self):
        with self.lock:
            self.targets.clear()
            self.base_moves.clear()

    def _get_logger_info(self, msg):
        self._logger.info(msg)

    def _set_all(self, pose):
        old = self.mode.data
        self._set_mode('position')
        self.move_to_pose({j: pose[j] for j in ('joint_lift', 'wrist_extension', 'joint_wrist_yaw',
                                                'joint_head_pan', 'joint_head_tilt')}, blocking=True)
        self._set_mode(old)

    def move_to_pose(self, pose, blocking=True, custom_contact_thresholds=False):
        log = self._logger
        now = time.time()
        with self.lock:
            if self.mode.data != 'position':
                log.error(f'sim driver: cannot execute goals while in mode={self.mode.data} ({pose})')
                return None
            if self._busy() and now - self.last_goal_time < GOAL_REJECT_TIME:
                log.warn(f'sim driver: goal rejected (another goal started {now - self.last_goal_time:.2f} s ago)')
                return None
            self.goal_id += 1
            my_goal = self.goal_id
            self.last_goal_time = now
            joints = []
            for j, g in pose.items():
                pos, vel = (g, None) if isinstance(g, (int, float)) else (g[0], g[1] if len(g) > 1 else None)
                if j in ('translate_mobile_base', 'rotate_mobile_base'):
                    self.base_moves.append([j, float(pos)])
                    continue
                if j not in rm.JOINTS:
                    log.warn(f'sim driver: unknown joint {j}')
                    continue
                lo, hi = LIMITS.get(j, (-1e9, 1e9))
                self.targets[j] = min(max(float(pos), lo), hi)
                self.speeds[j] = abs(vel) if vel else rm.DEFAULT_SPEED[j]
                joints.append(j)
        if not blocking:
            return SimpleNamespace(done=lambda: True)
        deadline = time.time() + 60.0
        while time.time() < deadline:
            with self.lock:
                if self.goal_id != my_goal:
                    return None                   # taken over by a newer goal, as the driver
                if not any(j in self.targets for j in joints) and not self.base_moves:
                    return SimpleNamespace(status=4)
            time.sleep(0.005)
        log.error('sim driver: goal timed out')
        return None

    def _busy(self):
        return bool(self.targets or self.base_moves)

    # --- simulation loops ---

    def stop(self):
        self._stop.set()

    def body(self):
        """The robot's arm, gripper and club for the camera picture (sensors.Body),
        in base_link, from the joints now."""
        with self.lock:
            joints = dict(self.joints)
        frames = rm.arm_frames(joints, GRIPPER_TIP_ABOVE_LIFT)
        p = {name: tuple(m[:3, 3]) for name, m in frames.items()}
        e, yaw = joints['wrist_extension'], joints['joint_wrist_yaw']
        hx, hy = club.club_head_at_impact(e)
        wx, wy = hx, -(ARM_END_OUT_AT_NO_EXTENSION + e)
        reach = wy - hy
        head = (wx + reach * math.sin(yaw), wy - reach * math.cos(yaw),
                joints['joint_lift'] + GRIPPER_TIP_ABOVE_LIFT - CLUB_DROP + 0.02)
        parts = [(p['link_lift'], p['link_arm_l0'], 0.04), (p['link_arm_l0'], p['link_wrist_yaw'], 0.04),
                 (p['link_wrist_yaw'], p['link_grasp_center'], 0.035),
                 (p['link_grasp_center'], head, 0.012), (head, head, 0.03)]
        return sensors.Body(parts=parts, labels=[(p['link_aruco_inner_wrist'], sensors.LABEL_SIZE)])

    def club_head(self):
        """Club head (x, y) and its velocity in the world, and the club's lowest point (m)."""
        with self.lock:
            e, yaw, lift = self.joints['wrist_extension'], self.joints['joint_wrist_yaw'], self.joints['joint_lift']
            yaw_rate = self.velocity['joint_wrist_yaw']
        hx, hy = club.club_head_at_impact(e)      # at yaw 0 (the measured club, if there is one)
        wx, wy = hx, -(ARM_END_OUT_AT_NO_EXTENSION + e)   # the wrist yaw axis
        reach = wy - hy                            # wrist to club head
        bx = wx + reach * math.sin(yaw)
        by = wy - reach * math.cos(yaw)
        vx, vy = reach * yaw_rate * math.cos(yaw), reach * yaw_rate * math.sin(yaw)
        x, y, a = self.world.snapshot()['base']
        c, s = math.cos(a), math.sin(a)
        head = (x + c * bx - s * by, y + s * bx + c * by)
        vel = (c * vx - s * vy, s * vx + c * vy)
        bottom = lift + GRIPPER_TIP_ABOVE_LIFT - CLUB_DROP
        return head, vel, bottom

    def _physics(self):
        last = time.time()
        while not self._stop.is_set():
            time.sleep(1.0 / PHYSICS_RATE)
            now = time.time()
            dt = min(now - last, 0.1)
            last = now
            with self.lock:
                if self.mode.data == 'position':
                    for j in list(self.targets):
                        err = self.targets[j] - self.joints[j]
                        step = self.speeds[j] * dt
                        if abs(err) <= max(step, JOINT_TOLERANCE):
                            self.joints[j] = self.targets.pop(j)
                            self.velocity[j] = 0.0
                        else:
                            self.joints[j] += math.copysign(step, err)
                            self.velocity[j] = math.copysign(self.speeds[j], err)
                    if self.base_moves:
                        self._base_move(dt)
                for j in rm.JOINTS:
                    if j not in self.targets:
                        self.velocity[j] = 0.0
                navigating = self.mode.data == 'navigation'
            head, vel, bottom = self.club_head()
            if bottom < 2 * sensors.BALL_RADIUS and math.hypot(*vel) > 0.05:
                with self.lock:
                    yaw_rate = self.velocity['joint_wrist_yaw']
                self.world.club_strike(head, vel, now, wrist_speed=abs(yaw_rate),
                                       heading=self.world.snapshot()['base'][2])
            self.world.step(dt, now, navigating)
            self.world.check_base_contact(now)
            self.tf2_buffer.record()
            self._deliver('/stretch/joint_states', self.joint_state)

    def _base_move(self, dt):
        kind, remaining = self.base_moves[0]
        speed = rm.BASE_SPEED if kind == 'translate_mobile_base' else rm.BASE_TURN_SPEED
        step = math.copysign(min(abs(remaining), speed * dt), remaining)
        w = self.world
        with w.lock:
            x, y, a = w.base
            if kind == 'translate_mobile_base':
                w.base = [x + step * math.cos(a), y + step * math.sin(a), a]
            else:
                w.base = [x, y, a + step]
        self.base_moves[0][1] -= step
        if abs(self.base_moves[0][1]) < 1e-6:
            self.base_moves.pop(0)

    def _deliver(self, topic, msg):
        for cb in list(self.subs.get(topic, [])):
            try:
                cb(msg)
            except Exception as e:      # a callback error shouldn't stop the sim
                self._logger.error(f'sim: callback on {topic} failed: {e}')

    def _camera(self):
        info = CameraInfo()
        info.width, info.height = rm.IMAGE_W, rm.IMAGE_H
        info.k = [rm.FX, 0.0, rm.CX, 0.0, rm.FY, rm.CY, 0.0, 0.0, 1.0]
        info.header.frame_id = 'camera_color_optical_frame'
        while not self._stop.is_set():
            start = time.time()
            with self.lock:
                cam = rm.head_frames(self.joints['joint_head_pan'],
                                     self.joints['joint_head_tilt'])['camera_color_optical_frame']
                stamp = self.get_clock().now().to_msg()      # when the picture is "taken"
            bgr, depth = sensors.render_camera(self.world, cam, self._rng, body=self.body())
            color = image_msg(bgr, 'bgr8')          # not cv_bridge: it fails on the robot (R3)
            dmsg = image_msg(depth, '16UC1')
            for m in (color, dmsg, info):
                m.header.frame_id, m.header.stamp = 'camera_color_optical_frame', stamp
            self._deliver('/camera/color/camera_info', info)
            self._deliver('/camera/depth/camera_info', info)
            self._deliver('/camera/aligned_depth_to_color/image_raw', dmsg)
            self._deliver('/camera/color/image_raw', color)
            time.sleep(max(0.0, 1.0 / CAMERA_FPS - (time.time() - start)))

    def _scans(self):
        while not self._stop.is_set():
            ranges = sensors.lidar_ranges(self.world)
            scan = LaserScan()
            scan.header.frame_id = 'laser'
            scan.header.stamp = self.get_clock().now().to_msg()
            scan.angle_min = -math.pi
            scan.angle_increment = 2 * math.pi / sensors.LIDAR_BEAMS
            scan.angle_max = scan.angle_min + scan.angle_increment * (sensors.LIDAR_BEAMS - 1)
            scan.range_min, scan.range_max = 0.05, sensors.LIDAR_MAX
            scan.ranges = [float(r) for r in ranges]
            self._deliver('/scan_filtered', scan)
            self._deliver('/scan', scan)
            time.sleep(1.0 / SCAN_RATE)
