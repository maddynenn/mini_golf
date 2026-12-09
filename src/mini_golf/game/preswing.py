"""The check before the swing (N5): is it still right to swing?

    problems = check(align_result, club_model, lidar_points_base, ...)   pure: [] = go
    fn = make_check(node, align_result)      for swing.swing(check=fn): logs and returns True/False

The head camera can't see the ball at the club head (R1: the robot hides that
spot), so the ball can't be re-measured there. Instead:
  - the ball was within BALL_TOL of where it should be (PRE_IMPACT_AHEAD in
    front of the club head) at N4's last camera measurement;
  - the blind move went as commanded: odometry within ODOM_TOL of it;
  - no lidar return (/scan_filtered, in base_link) is in the area the club
    sweeps: within the club's reach + the putter head's toe (+ ARC_MARGIN) of
    the wrist, between the
    backswing and the follow-through angles (+ ARC_ANGLE_MARGIN). Returns
    within CLUB_SELF_ANGLE of the club's angle now, or within CLUB_SELF_WIDTH of
    its line, are the club itself (it is lowered at the backswing when this
    runs) and are ignored. The lidar is 17 cm up, so it sees anything taller
    (every obstacle is), but not the ball.

R3 (2026-12-07): the check with the club lowered called off a swing that was
lined up: 11 returns, the nearest 16 cm from the wrist and ~10 deg off the
wrist yaw (the shaft's width and the lidar's noise: 3 cm there). An angle alone
is too narrow near the wrist, hence CLUB_SELF_WIDTH. (The wrist also stops at
about -1.29 rad, short of swing.BACKSWING_YAW; the club's angle is the measured
yaw, so that doesn't matter here.)
R3, two more runs (with the lowered-club scan saved): still called off, by 4
returns 17-20 cm from the wrist, 3.5-4.7 cm to the side of the club's line (the
shaft where it crosses the lidar's height; absent with the club tucked), on
the side away from the downswing. The swept area used to reach ARC_ANGLE_MARGIN
behind BACKSWING_YAW (-1.57), where the club never goes (it stops at ~-1.29).
Now, with the club's angle measured, the area starts at the club: what is
behind its line is not in the downswing's way.
R5 (2026-12-08): returns within feasibility.PIN_ARC_IGNORE of the pin are
left out, as the planner's stance leaves the pin out of the swing arc (a shot
from within ~0.6 m of the pin sweeps over it).
"""
import math

from mini_golf.game.feasibility import CLUB_TOE, PIN_ARC_IGNORE, SWEEP_ANGLE_MARGIN, SWEEP_REACH_MARGIN
from mini_golf.robot_specs import ARM_END_OUT_AT_NO_EXTENSION

BALL_TOL = 0.02             # m
ODOM_TOL = 0.01             # m
ARC_MARGIN = SWEEP_REACH_MARGIN     # m beyond the club's reach (the planner's stance uses the
                                    # same area: feasibility.py)
ARC_INNER = 0.10            # m: returns this close to the wrist are the arm/gripper
ARC_ANGLE_MARGIN = SWEEP_ANGLE_MARGIN
CLUB_SELF_ANGLE = math.radians(10)
CLUB_SELF_WIDTH = 0.04      # m either side of the club's line (shaft and head width + lidar noise)


def club_geometry(extension, club_model):
    """(wrist (x, y), reach) in base_link: the wrist yaw axis and the distance
    from it to the club head (as in robot_body.club_head)."""
    hx, hy = club_model.head(extension)
    wrist = (hx, -(ARM_END_OUT_AT_NO_EXTENSION + extension))
    return wrist, wrist[1] - hy


def club_angle(wrist, p):
    """The wrist yaw at which the club points at p (yaw 0 = straight out, -y;
    + = turning forward, as joint_wrist_yaw)."""
    return math.atan2(p[0] - wrist[0], -(p[1] - wrist[1]))


def _on_club(r, da):
    """True for a return r from the wrist, da (rad) from the club's angle: on the
    club (within CLUB_SELF_ANGLE, or CLUB_SELF_WIDTH of its line)."""
    da = math.atan2(math.sin(da), math.cos(da))
    return abs(da) < CLUB_SELF_ANGLE or (math.cos(da) > 0 and r * abs(math.sin(da)) < CLUB_SELF_WIDTH)


def arc_intrusions(points, wrist, reach, from_yaw, to_yaw, club_yaw=None):
    """Points [(x, y)] (base_link) inside the swept area. With club_yaw (the
    club's measured angle: it is lowered at the backswing) the area starts at
    the club, not at from_yaw: the downswing goes from where the club is to
    to_yaw, and nothing behind the club's line is in its way."""
    if club_yaw is None:
        lo, hi = min(from_yaw, to_yaw) - ARC_ANGLE_MARGIN, max(from_yaw, to_yaw) + ARC_ANGLE_MARGIN
    elif to_yaw >= club_yaw:
        lo, hi = club_yaw, to_yaw + ARC_ANGLE_MARGIN
    else:
        lo, hi = to_yaw - ARC_ANGLE_MARGIN, club_yaw
    out = []
    for p in points:
        r = math.hypot(p[0] - wrist[0], p[1] - wrist[1])
        if not ARC_INNER <= r <= reach + CLUB_TOE + ARC_MARGIN:
            continue
        a = club_angle(wrist, p)
        if not lo <= a <= hi:
            continue
        if club_yaw is not None and _on_club(r, a - club_yaw):
            continue                                # the club itself
        out.append(p)
    return out


def to_base(pose, p):
    """World point p in base_link for a robot at pose (x, y, yaw)."""
    dx, dy = p[0] - pose[0], p[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (c * dx + s * dy, -s * dx + c * dy)


def check(result, club_model, lidar_points, from_yaw, to_yaw, club_yaw=None,
          ball_tol=BALL_TOL, odom_tol=ODOM_TOL, pin_base=None):
    """Problems (strings; [] = fine to swing) for an approach.AlignResult,
    the club, and lidar returns in base_link (None = no scan). pin_base: the
    pin in base_link (or None); returns within PIN_ARC_IGNORE of it are left out."""
    problems = []
    if result is None or not result.ok:
        return ['not lined up' + ('' if result is None else f': {result.reason}')]
    off = math.hypot(result.along, result.side)
    if off > ball_tol:
        problems.append(f'the ball was {off * 100:.1f} cm off at the last look')
    if result.blind_commanded is not None:
        if result.blind_moved is None or abs(result.blind_moved - result.blind_commanded) > odom_tol:
            moved = 'unknown' if result.blind_moved is None else f'{result.blind_moved * 100:.1f} cm'
            problems.append(f'the blind move was {result.blind_commanded * 100:.1f} cm, odometry '
                            f'says {moved}')
    if lidar_points is None:
        problems.append('no lidar scan to check the swing arc')
    else:
        wrist, reach = club_geometry(result.extension, club_model)
        if pin_base is not None:
            lidar_points = [p for p in lidar_points
                            if math.hypot(p[0] - pin_base[0], p[1] - pin_base[1]) > PIN_ARC_IGNORE]
        bad = arc_intrusions(lidar_points, wrist, reach, from_yaw, to_yaw, club_yaw)
        if bad:
            near = min(bad, key=lambda p: math.hypot(p[0] - wrist[0], p[1] - wrist[1]))
            rn = math.hypot(near[0] - wrist[0], near[1] - wrist[1])
            where = ''
            if club_yaw is not None:
                where = (f', {rn * 100:.0f} cm from the wrist, '
                         f'{math.degrees(club_angle(wrist, near) - club_yaw):+.0f} deg from the club')
            problems.append(f'{len(bad)} lidar returns in the swing arc (nearest at '
                            f'({near[0]:.2f}, {near[1]:.2f}) in base_link{where})')
    return problems


# --- With ROS ---

def make_check(node, result, club_model=None, on_scan=None, pin=None, frame=None):
    """A function for swing.swing(check=...): runs check() with the latest scan
    (needs goal.setup(node)), logs the problems, and returns True if there are
    none. The club is lowered at the backswing when the swing calls it.
    on_scan(points, problems): called with the scan used (for the log).
    pin: the pin's (x, y) in frame, left out of the swing arc (None: nothing is)."""
    def run():
        from mini_golf.manipulation import arm, club, swing
        from mini_golf.navigation import goal
        from mini_golf.perception import target_detector
        model = club.CLUB if club_model is None else club_model
        log = node.get_logger()
        pts, _, _ = target_detector.lidar_points(node, 'base_link')
        joints = arm.joint_positions(node) or {}
        pin_base = None
        if pin is not None:
            pose = goal.world_pose(node, frame)
            if pose is None:
                log.warn('pre-swing check: no robot pose, so the pin is not left out of the swing arc')
            else:
                pin_base = to_base(pose, pin)
        problems = check(result, model, pts, swing.BACKSWING_YAW, swing.IMPACT_YAW,
                         club_yaw=joints.get('joint_wrist_yaw'), pin_base=pin_base)
        if on_scan is not None:
            try:
                on_scan(pts, problems)
            except Exception as e:              # the log must never stop the swing
                log.warn(f'pre-swing check: not logged ({e})')
        for p in problems:
            log.warn(f'pre-swing check: {p}')
        if not problems:
            log.info('pre-swing check: ok')
        return not problems
    return run
