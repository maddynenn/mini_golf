"""Choosing the shot (G3): which direction and swing speed, from where the ball
is, the pin, and the obstacle map. Pure logic (no ROS).

    plan = plan_shot(grid, ball, target)
    plan.best            the chosen Candidate (None if the ball is stuck)
    plan.top             the best few (so the drive can fall back to the next)
    plan.reason          why there is no shot, if there isn't
    c.direction, c.speed      where the ball should go (rad, world) and the downswing speed
    c.p_hit, c.score, c.stance.pose, c.rests (simulated rest points), c.expected_rest

How:
  1. Directions: every COARSE_STEP round the ball whose stance is ok
     (game/feasibility.stance: room for the base, nothing but the pin in the
     swing arc; the robot faces the direction minus the swing's bias) and with a free run
     for the ball; plus the direct line to the pin.
  2. Speeds: SPEEDS spread over the calibrated range (game/shot_model.MODEL),
     plus, along the direct line, the speed that rolls to the pin + OVERSHOOT.
  3. Each (direction, speed): N noisy launches with the calibrated scatter
     (distance and direction), rolled on the map with bounces (game/ball_model,
     the pin as the target, not a wall).
  4. Score = P(hit) x W_HIT + the mean value of the misses' rest points:
     -(distance to the pin by ball path, game/feasibility.distance_field),
     minus NEAR_WALL_PENALTY if it stops near an obstacle (it may not be
     playable there) and UNREACHABLE_PENALTY if the pin can't be reached from
     there at all. A hit ends the hole, so W_HIT is worth several metres.
  5. Coarse to fine: the best few are refined (directions in FINE_STEP,
     neighbouring speeds) with more launches.
Direct shots, bank shots (the map's walls bounce the ball) and lay-ups (a
short shot that leaves the ball closer, round a corner) all come from the same
search. If no direction has an ok stance, the ball is stuck; with force=True
the planner then plays anyway: every direction with a free run (or, if none,
every direction) with its stance as it is, problems and all.

The pin is narrow (a ~6.4 cm hit window) and the swing scatters (R2: +-3.2 deg,
3 % in distance), so beyond ~1.5 m a direct shot rarely scores better than a
lay-up; the longest roll is ~1.8 m (R2), so far pins take several strokes.
"""
import math
import time
from collections import namedtuple

import numpy as np

from mini_golf.game import ball_model, feasibility

COARSE_STEP = math.radians(5)       # rad between the directions tried first
FINE_STEP = math.radians(1)         # rad, refining round the best
FINE_SPAN = math.radians(4)         # rad either side of a good direction, refined
SPEEDS = 6                          # speeds across the calibrated range, first pass
N_COARSE, N_FINE = 16, 48           # noisy launches per candidate, first pass and refined
TOP_REFINE = 4                      # best candidates refined
TOP_KEEP = 5                        # candidates returned
SEED_APART = math.radians(10)       # refined candidates start at least this far apart...
KEEP_APART = math.radians(6)        # ...and those returned are this far apart (a fallback
                                    # should be a different shot, not the same one nudged)
W_HIT = 6.0                         # m: a hit is worth this much distance saved
OVERSHOOT = 0.4                     # m past the pin for the direct shot's speed
NEAR_WALL = 0.15                    # m: a rest this close to an obstacle may be unplayable...
NEAR_WALL_PENALTY = 1.0             # ...m of value lost
UNREACHABLE_PENALTY = 10.0          # m: a rest from which the pin can't be reached by ball path
PIN_IGNORE = 0.09                   # m round the pin left out of the ball's map (it's the target)
SEED = 1

Candidate = namedtuple('Candidate', 'direction speed p_hit score mean_value rests stance expected_rest')
Plan = namedtuple('Plan', 'best top reason evaluated seconds')


def _ball_grid(grid, target):
    """The map the ball rolls on: the pin left out (it's the target, not a wall)."""
    g = grid.copy()
    g.ignore_disc(target[0], target[1], PIN_IGNORE)
    return g


def rest_value(field, ball_grid, rest):
    """Value (m, higher is better) of the ball stopping at rest without a hit."""
    d = field.value(*rest)
    if not math.isfinite(d):
        return -UNREACHABLE_PENALTY
    v = -d
    if ball_grid.distance_to_obstacle(*rest) < NEAR_WALL + ball_model.DEFAULT_PARAMS.ball_radius:
        v -= NEAR_WALL_PENALTY
    return v


def evaluate(ball_grid, field, ball, target, direction, speed, model, params, target_radius, n, rng):
    """(p_hit, mean value of the misses, rests, score) for n noisy launches."""
    hits, values, rests = 0, [], []
    for _ in range(n):
        d, dir_noise = model.sample(speed, rng)            # dir_noise includes the bias...
        ang = direction + (dir_noise - model.direction_bias)   # ...which the stance allowed for
        v0 = math.sqrt(2 * params.decel * max(d, 0.0))
        path = ball_model.simulate(ball_grid, ball, ball_model.launch_velocity(v0, ang), target=target,
                                   target_radius=target_radius, params=params)
        rests.append(path.rest)
        if path.hit_target:
            hits += 1
        else:
            values.append(rest_value(field, ball_grid, path.rest))
    p = hits / n
    mean_value = float(np.mean(values)) if values else 0.0
    return p, mean_value, rests, p * W_HIT + (1 - p) * mean_value


def plan_shot(grid, ball, target, model=None, target_radius=None, params=None, seed=SEED,
              extension=None, club_model=None, force=False):
    """The Plan for the ball at ball ((x, y)) and the pin at target, on grid
    (world.obstacles.ObstacleGrid with the pin in it as an obstacle, as the
    lidar sees it). model: shot_model.ShotModel (default the calibration);
    target_radius: the pin's radius at ball height (default course.TARGET_SHAPE).
    force: when no direction has an ok stance, plan anyway with the stances
    that aren't ok (the returned plan's reason says so) instead of None."""
    t0 = time.perf_counter()
    if model is None:
        from mini_golf.game import shot_model
        model = shot_model.MODEL
    if target_radius is None:
        from mini_golf.game import course
        target_radius = course.TARGET_SHAPE.diameter_at_ball_height / 2
    params = ball_model.params_from_model(model) if params is None else params
    rng = np.random.default_rng(seed)
    ball_grid = _ball_grid(grid, target)
    arc_grid = feasibility.without_pin(grid, target)     # the club may sweep over the pin
    field = feasibility.distance_field(ball_grid, target, target_radius)
    direct = math.atan2(target[1] - ball[1], target[0] - ball[0])

    # 1. directions with an ok stance and a free run
    def ok(direction):
        if feasibility.free_run(ball_grid, ball, direction) < feasibility.MIN_FREE_RUN - 1e-9:
            return None
        st = feasibility.stance(grid, ball, direction, extension, club_model, model.direction_bias,
                                arc_grid=arc_grid)
        return st if st.ok else None
    dirs = {}
    n_dirs = int(round(2 * math.pi / COARSE_STEP))
    for d in [direct] + [direct + k * COARSE_STEP for k in range(1, n_dirs)]:
        st = ok(d)
        if st is not None:
            dirs[d] = st
    forced = ''
    if not dirs and force:
        forced = 'forced: no direction has room for the robot and the swing'
        def ok(direction):                                       # noqa: F811 (relaxed)
            return feasibility.stance(grid, ball, direction, extension, club_model, model.direction_bias,
                                      arc_grid=arc_grid)
        all_dirs = [direct] + [direct + k * COARSE_STEP for k in range(1, n_dirs)]
        run = [d for d in all_dirs
               if feasibility.free_run(ball_grid, ball, d) >= feasibility.MIN_FREE_RUN - 1e-9]
        dirs = {d: ok(d) for d in (run or all_dirs)}
    if not dirs:
        return Plan(None, [], 'no direction has room for the robot and the swing: the ball is stuck',
                    0, time.perf_counter() - t0)

    # 2. speeds
    speeds = list(np.linspace(model.min_speed, model.max_speed, SPEEDS))
    to_pin = math.dist(ball, target) - target_radius - ball_model.DEFAULT_PARAMS.ball_radius
    direct_speed = model.speed_for_distance(to_pin + OVERSHOOT)

    # 3-4. coarse pass
    evaluated = 0
    scored = []
    for d, st in dirs.items():
        sps = speeds + ([direct_speed] if d == direct else [])
        for sp in sps:
            p, mv, rests, score = evaluate(ball_grid, field, ball, target, d, sp, model, params,
                                           target_radius, N_COARSE, rng)
            evaluated += 1
            scored.append((score, d, sp))
    scored.sort(reverse=True)

    # 5. refine round the best (distinct directions)
    seeds = []
    for score, d, sp in scored:
        if all(abs(_wrap(d - d2)) > SEED_APART for d2, sp2 in seeds):
            seeds.append((d, sp))
        if len(seeds) >= TOP_REFINE:
            break
    step_sp = (model.max_speed - model.min_speed) / max(SPEEDS - 1, 1)
    results = {}
    for d0, sp0 in seeds:
        for k in range(-int(FINE_SPAN / FINE_STEP), int(FINE_SPAN / FINE_STEP) + 1):
            d = d0 + k * FINE_STEP
            st = dirs.get(d0) if k == 0 else ok(d)
            if st is None:
                continue
            for sp in (sp0 - step_sp / 2, sp0, sp0 + step_sp / 2):
                sp = min(max(sp, model.min_speed), model.max_speed)
                key = (round(d, 4), round(sp, 3))
                if key in results:
                    continue
                p, mv, rests, score = evaluate(ball_grid, field, ball, target, d, sp, model, params,
                                               target_radius, N_FINE, rng)
                evaluated += 1
                rest = (float(np.mean([r[0] for r in rests])), float(np.mean([r[1] for r in rests])))
                results[key] = Candidate(_wrap(d), float(sp), p, score, mv, rests, st, rest)
    top = sorted(results.values(), key=lambda c: -c.score)
    # keep distinct ones (for falling back to a different stance)
    keep = []
    for c in top:
        if all(abs(_wrap(c.direction - k.direction)) > KEEP_APART for k in keep):
            keep.append(c)
        if len(keep) >= TOP_KEEP:
            break
    return Plan(keep[0], keep, forced, evaluated, time.perf_counter() - t0)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def describe(c, ball, target):
    """One line about a candidate, for logs."""
    off = math.degrees(_wrap(c.direction - math.atan2(target[1] - ball[1], target[0] - ball[0])))
    return (f'{math.degrees(c.direction):+6.1f} deg ({off:+.1f} from the pin), {c.speed:.2f} rad/s: '
            f'P(hit) {c.p_hit * 100:.0f} %, misses end ~{-c.mean_value:.2f} m from the pin '
            f'(score {c.score:.2f}), rest ~({c.expected_rest[0]:.2f}, {c.expected_rest[1]:.2f})')


def draw(grid, ball, target, plan, scale=4):
    """A picture of the plan on the map: the ball, the pin, the best
    candidates' simulated rest points (best in green), and the best's stance."""
    import cv2
    from mini_golf.world import obstacles
    colours = [(0, 170, 0), (0, 140, 255), (200, 0, 200), (255, 120, 0), (120, 120, 120)]

    def extra(img, to_px):
        for i, c in reversed(list(enumerate(plan.top))):
            for r in c.rests:
                cv2.circle(img, to_px(*r), 2, colours[i % len(colours)], -1)
            cv2.line(img, to_px(*ball), to_px(ball[0] + 0.6 * math.cos(c.direction),
                                             ball[1] + 0.6 * math.sin(c.direction)),
                     colours[i % len(colours)], 1)
        cv2.drawMarker(img, to_px(*target), (0, 0, 220), cv2.MARKER_STAR, 12, 2)
        cv2.circle(img, to_px(*ball), 4, (0, 0, 0), -1)
    robot = plan.best.stance.pose if plan.best is not None else None
    return obstacles.draw(grid, robot, [], scale=scale, extra=extra)
