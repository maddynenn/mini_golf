"""The simulated room: walls, round boxes, the pin, the ball and the robot's base.

Everything is in the odom frame (the fake's map frame is the same). The ball
rolls with a constant deceleration, bounces off the walls, boxes and the pin
(keeping RESTITUTION of its speed), and stops when slow. A hit on the pin can
nudge it (PIN_PUSH), as a real pin wobbles a little.
"""
import math
import threading

ROLL_DECEL = 0.4            # m/s^2 on the simulated floor
RESTITUTION = 0.6           # speed kept after a bounce
STOP_SPEED = 0.01           # m/s
BALL_RADIUS = 0.021335
PIN_PUSH = 0.02             # m the pin moves when hit hard
PIN_PUSH_SPEED = 0.3        # m/s, harder hits than this move the pin
CLUB_HIT_RADIUS = 0.035     # m, ball centre to club head centre for a hit
CLUB_HIT_GAIN = 1.0         # ball speed / club head speed at the hit


# A standard bowling pin's radius (m) against height (m), roughly from its
# published dimensions: 5.2 cm across at the base, 12.1 cm at its widest
# (11.4 cm up), a 4.6 cm neck (25 cm up), 38.1 cm tall.
# (height, radius) m. Measured in R1: 8.6 cm wide at ball height, 11.1 cm at 17 cm.
PIN_PROFILE = [(0.0, 0.026), (0.021, 0.043), (0.05, 0.050), (0.08, 0.056), (0.114, 0.0605),
               (0.15, 0.0585), (0.17, 0.0555), (0.19, 0.050), (0.254, 0.023), (0.29, 0.025),
               (0.32, 0.031), (0.35, 0.029), (0.381, 0.012)]


def pin_radius(z):
    """The bowling pin's radius (m) at height z (m)."""
    for (z0, r0), (z1, r1) in zip(PIN_PROFILE, PIN_PROFILE[1:]):
        if z <= z1:
            return r0 + (r1 - r0) * (max(z, z0) - z0) / (z1 - z0)
    return PIN_PROFILE[-1][1]


BASE_TOUCH = 0.17 + BALL_RADIUS   # m, ball centre to base centre when the base (~0.34 m
                                 # across) touches it
PIN_RADIUS_AT_BALL = pin_radius(BALL_RADIUS)   # where the ball touches it (~4.3 cm)


class World:
    def __init__(self, room=(-2.0, 6.0, -3.0, 3.0), robot=(0.0, 0.0, 0.0), ball=None, pin=None,
                 boxes=(), decel=ROLL_DECEL, hand_roll=(0.8, 0.0), decoys=(), close_boxes=(),
                 close_range=0.8, amcl_error=(0.0, 0.0, 0.0), amcl_std=(0.03, 0.03, 0.035),
                 amcl_events=()):
        """room: (x_min, x_max, y_min, y_max) walls. robot: base (x, y, yaw).
        ball, pin: (x, y) or None. boxes: [(x, y, radius, height)] (round boxes).
        hand_roll: velocity (vx, vy in the robot's frame) the "person" rolls the
        ball at when a script asks for it. decoys: [(x, y, radius)] flat white
        things on the floor (paper scraps, tape) that look like a ball to the
        camera: R2's false balls. close_boxes: boxes as boxes=, but the lidar only
        sees them from within close_range of the robot (R4: the side of a box the
        first look couldn't see, found by the pre-swing check right beside it).
        amcl_error, amcl_std, amcl_events: the fake AMCL's error (dx, dy, dyaw),
        the uncertainty it reports, and later losses [(metres driven, error,
        std)] (devtools/sim/fake_amcl.py; course mode only)."""
        self.lock = threading.RLock()
        self.room = room
        self.base = list(robot)
        self.ball = None if ball is None else [ball[0], ball[1], 0.0, 0.0]
        self.pin = None if pin is None else list(pin)
        self.boxes = [tuple(b) for b in boxes] + [tuple(b) for b in close_boxes]
        self.close_boxes = [tuple(b) for b in close_boxes]
        self.close_range = close_range
        self.decoys = [tuple(d) for d in decoys]
        self.amcl_error = tuple(amcl_error)
        self.amcl_std = tuple(amcl_std)
        self.amcl_events = [tuple(e) for e in amcl_events]
        self.pose_estimates = 0
        self.decel = decel
        self.hand_roll = hand_roll
        self.cmd_vel = (0.0, 0.0)
        self.cmd_vel_time = -1e9
        self.events = []                 # (time, what) for tests: 'hit', 'pin_hit', 'bounce',
                                         # 'base touched ball'
        self.ball_mark = None            # ((x, y), time) the game marked the ball for Nav2
        self.pin_hits = 0

    # --- people ---

    def place_ball(self, x, y):
        with self.lock:
            self.ball = [x, y, 0.0, 0.0]

    def remove_ball(self):
        with self.lock:
            self.ball = None

    def roll_ball(self, vx, vy):
        with self.lock:
            if self.ball is not None:
                self.ball[2], self.ball[3] = vx, vy

    def push_pin(self, dx, dy):
        with self.lock:
            if self.pin is not None:
                self.pin[0] += dx
                self.pin[1] += dy

    # --- physics ---

    def step(self, dt, now, base_moving):
        with self.lock:
            if base_moving and now - self.cmd_vel_time < 0.5:
                v, w = self.cmd_vel
                x, y, a = self.base
                self.base = [x + v * math.cos(a) * dt, y + v * math.sin(a) * dt, a + w * dt]
            if self.ball is None:
                return
            x, y, vx, vy = self.ball
            speed = math.hypot(vx, vy)
            if speed < STOP_SPEED:
                self.ball[2] = self.ball[3] = 0.0
                return
            new = max(0.0, speed - self.decel * dt)
            vx, vy = vx * new / speed, vy * new / speed
            x, y = x + vx * dt, y + vy * dt
            x, y, vx, vy = self._bounce(x, y, vx, vy, now)
            self.ball = [x, y, vx, vy]

    def _bounce(self, x, y, vx, vy, now):
        x0, x1, y0, y1 = self.room
        r = BALL_RADIUS
        if x < x0 + r or x > x1 - r:
            x = min(max(x, x0 + r), x1 - r)
            vx, vy = -vx * RESTITUTION, vy * RESTITUTION
            self.events.append((now, 'bounce'))
        if y < y0 + r or y > y1 - r:
            y = min(max(y, y0 + r), y1 - r)
            vx, vy = vx * RESTITUTION, -vy * RESTITUTION
            self.events.append((now, 'bounce'))
        circles = [(bx, by, br, 'bounce') for bx, by, br, _ in self.boxes]
        if self.pin is not None:
            circles.append((self.pin[0], self.pin[1], PIN_RADIUS_AT_BALL, 'pin_hit'))
        for cx, cy, cr, what in circles:
            dx, dy = x - cx, y - cy
            d = math.hypot(dx, dy)
            if 0 < d < cr + r:
                nx, ny = dx / d, dy / d
                vn = vx * nx + vy * ny
                if vn < 0:                                   # moving into it
                    if what == 'pin_hit':
                        self.pin_hits += 1
                        if -vn > PIN_PUSH_SPEED:
                            self.push_pin(-nx * PIN_PUSH, -ny * PIN_PUSH)
                    vx, vy = (vx - 2 * vn * nx) * RESTITUTION, (vy - 2 * vn * ny) * RESTITUTION
                    self.events.append((now, what))
                x, y = cx + nx * (cr + r), cy + ny * (cr + r)
        return x, y, vx, vy

    def club_strike(self, head, head_velocity, now, wrist_speed=None, heading=None):
        """The club head is at head (x, y) moving at head_velocity: hit the ball
        if it is there and still. With a swing model (self.swing_model, see
        use_calibrated_swing) the ball instead rolls the model's distance for the
        wrist speed, leaving its bias left of the robot's heading, with its
        scatter: like the real robot's shots."""
        with self.lock:
            if self.ball is None or math.hypot(self.ball[2], self.ball[3]) > 0.05:
                return False
            if math.hypot(self.ball[0] - head[0], self.ball[1] - head[1]) > CLUB_HIT_RADIUS:
                return False
            model = getattr(self, 'swing_model', None)
            if model is not None and wrist_speed is not None and heading is not None:
                d = model.distance(wrist_speed) * max(0.0, 1 + self._swing_rng.normal(0, model.distance_sd))
                a = heading + model.direction_bias + self._swing_rng.normal(0, model.direction_sd)
                v0 = math.sqrt(2 * self.decel * d)
                self.ball[2], self.ball[3] = v0 * math.cos(a), v0 * math.sin(a)
            else:
                self.ball[2] = head_velocity[0] * CLUB_HIT_GAIN
                self.ball[3] = head_velocity[1] * CLUB_HIT_GAIN
            self.events.append((now, 'hit'))
            return True

    def use_calibrated_swing(self, model=None, seed=0):
        """Make shots follow a shot_model.ShotModel (default the calibration in
        config/swing_calibration.yaml, i.e. R2's), with its scatter, from seed."""
        import numpy as np
        if model is None:
            from mini_golf.game import shot_model
            model = shot_model.MODEL
        self.swing_model = model
        self._swing_rng = np.random.default_rng(seed)
        self.decel = model.decel          # the floor the calibration was made on

    def ball_moving(self):
        with self.lock:
            return self.ball is not None and math.hypot(self.ball[2], self.ball[3]) > STOP_SPEED

    def check_base_contact(self, now):
        """If the base overlaps the ball (the rules don't allow it), push the ball
        out and record 'base touched ball'."""
        with self.lock:
            if self.ball is None:
                return
            x, y, _ = self.base
            dx, dy = self.ball[0] - x, self.ball[1] - y
            d = math.hypot(dx, dy)
            if d < BASE_TOUCH:
                ux, uy = (dx / d, dy / d) if d > 1e-6 else (1.0, 0.0)
                self.ball[0], self.ball[1] = x + ux * BASE_TOUCH, y + uy * BASE_TOUCH
                self.events.append((now, 'base touched ball'))

    def set_pose_estimate(self, std=(0.03, 0.03, 0.035)):
        """A person set the 2D Pose Estimate in RViz: AMCL knows the pose again."""
        with self.lock:
            self.amcl_error = (0.0, 0.0, 0.0)
            self.amcl_std = tuple(std)
            self.pose_estimates += 1

    def snapshot(self):
        with self.lock:
            return {'base': tuple(self.base), 'ball': None if self.ball is None else tuple(self.ball),
                    'pin': None if self.pin is None else tuple(self.pin), 'boxes': list(self.boxes),
                    'room': self.room, 'decoys': list(self.decoys),
                    'close_boxes': list(self.close_boxes), 'close_range': self.close_range}
