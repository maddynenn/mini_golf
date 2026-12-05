"""Where a hit ball goes: a roll on the obstacle map, with bounces, until it
stops or touches the target. Pure logic (no ROS), for shot planning (G3).

    path = simulate(grid, start, velocity, target=(x, y))
    path.rest, path.hit_target, path.closest, path.contacts, path.points

The ball slows at a constant rolling deceleration (Params.decel, measured by
the swing calibration, shot_model.MODEL.decel). When it reaches an obstacle
(world.obstacles.ObstacleGrid: map walls and lidar marks) it bounces: its
velocity is reflected about the obstacle's normal (the grid's distance-field
gradient) and keeps Params.restitution of its speed. It stops below
Params.stop_speed. The target is a disc (its radius at ball height), checked
exactly along each step; the target's own cells should be left out of the grid
(grid.ignore_disc) so it isn't also a wall.

Steps are adaptive: up to MAX_STEP in open floor, MIN_STEP near obstacles or
the target, so a 3 m shot takes a few hundred steps at most.
"""
import math
from collections import namedtuple

Params = namedtuple('Params', 'decel restitution ball_radius stop_speed')
DEFAULT_PARAMS = Params(decel=0.4, restitution=0.6, ball_radius=0.021335, stop_speed=0.01)
MIN_STEP, MAX_STEP = 0.01, 0.10     # m of travel per step
POINT_EVERY = 0.05                  # m between recorded path points
MAX_CONTACTS = 20
MAX_TIME = 60.0                     # s

BallPath = namedtuple('BallPath', 'points rest hit_target closest contacts time')
# points: [(x, y), ...] every ~POINT_EVERY along the way (first = start, last =
# rest or the hit). rest: where it stopped, or where it touched the target.
# hit_target: True if it touched the target. closest: the smallest distance from
# the ball's centre to the target's centre (inf if no target). contacts:
# [(x, y), ...] where it bounced. time: s until it stopped or hit.


def params_from_model(model, restitution=DEFAULT_PARAMS.restitution):
    """Params with the deceleration from a shot_model.ShotModel."""
    return DEFAULT_PARAMS._replace(decel=model.decel, restitution=restitution)


def _segment_point_distance(a, b, p):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy)), t


def simulate(grid, start, velocity, target=None, target_radius=0.033, params=DEFAULT_PARAMS):
    """Roll a ball from start ((x, y)) at velocity ((vx, vy), m/s) on grid.
    target: (x, y) of the target or None; target_radius: its radius where the
    ball touches it (m). Returns a BallPath."""
    r = params.ball_radius
    x, y = float(start[0]), float(start[1])
    vx, vy = float(velocity[0]), float(velocity[1])
    hit_dist = None if target is None else target_radius + r
    closest = math.inf if target is None else math.hypot(x - target[0], y - target[1])
    points, contacts = [(x, y)], []
    since_point = 0.0
    t = 0.0
    if grid is not None and grid.distance_to_obstacle(x, y) < r:
        return BallPath(points, (x, y), False, closest, contacts, 0.0)   # starts inside something
    while t < MAX_TIME:
        speed = math.hypot(vx, vy)
        if speed < params.stop_speed:
            break
        clear = math.inf if grid is None else grid.distance_to_obstacle(x, y) - r
        if hit_dist is not None:
            clear = min(clear, math.hypot(x - target[0], y - target[1]) - hit_dist)
        step = min(MAX_STEP, max(MIN_STEP, clear - MIN_STEP / 2))
        stop_dist = speed * speed / (2 * params.decel)
        step = min(step, stop_dist)
        # constant deceleration over the step
        new_speed = math.sqrt(max(0.0, speed * speed - 2 * params.decel * step))
        dt = 2 * step / (speed + new_speed) if speed + new_speed > 0 else 0.0
        ux, uy = vx / speed, vy / speed
        nx, ny = x + ux * step, y + uy * step
        if hit_dist is not None:
            d, f = _segment_point_distance((x, y), (nx, ny), target)
            closest = min(closest, d)
            if d <= hit_dist:
                # stop where it first touches the target
                a = (ux * (x - target[0]) + uy * (y - target[1]))
                c = (x - target[0]) ** 2 + (y - target[1]) ** 2 - hit_dist ** 2
                s = max(0.0, -a - math.sqrt(max(0.0, a * a - c)))
                hx, hy = x + ux * s, y + uy * s
                points.append((hx, hy))
                return BallPath(points, (hx, hy), True, d, contacts, t + dt * s / max(step, 1e-9))
        if grid is not None and grid.distance_to_obstacle(nx, ny) < r:
            n = grid.normal(x, y)
            if n is None or len(contacts) >= MAX_CONTACTS:
                break                                   # stuck: stays where it is
            vn = vx * n[0] + vy * n[1]
            if vn < 0:
                vx, vy = vx - 2 * vn * n[0], vy - 2 * vn * n[1]
            vx, vy = vx * params.restitution * new_speed / speed, vy * params.restitution * new_speed / speed
            contacts.append((x, y))
            t += dt
            continue
        x, y = nx, ny
        vx, vy = ux * new_speed, uy * new_speed
        t += dt
        since_point += step
        if since_point >= POINT_EVERY:
            points.append((x, y))
            since_point = 0.0
    if points[-1] != (x, y):
        points.append((x, y))
    return BallPath(points, (x, y), False, closest, contacts, t)


def launch_velocity(speed, direction):
    """(vx, vy) for a ball leaving at speed (m/s) towards direction (rad)."""
    return speed * math.cos(direction), speed * math.sin(direction)
