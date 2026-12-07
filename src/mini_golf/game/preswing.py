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
    within CLUB_SELF_ANGLE of the club's angle now are the club itself (it is
    lowered at the backswing when this runs) and are ignored. The lidar is 17 cm
    up, so it sees anything taller (every obstacle is), but not the ball.
"""
import math

from mini_golf.game.feasibility import CLUB_TOE
from mini_golf.robot_specs import ARM_END_OUT_AT_NO_EXTENSION

BALL_TOL = 0.02             # m
ODOM_TOL = 0.01             # m
ARC_MARGIN = 0.10           # m beyond the club's reach
ARC_INNER = 0.10            # m: returns this close to the wrist are the arm/gripper
ARC_ANGLE_MARGIN = math.radians(15)
CLUB_SELF_ANGLE = math.radians(10)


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


def arc_intrusions(points, wrist, reach, from_yaw, to_yaw, club_yaw=None):
    """Points [(x, y)] (base_link) inside the swept area."""
    lo, hi = min(from_yaw, to_yaw) - ARC_ANGLE_MARGIN, max(from_yaw, to_yaw) + ARC_ANGLE_MARGIN
    out = []
    for p in points:
        r = math.hypot(p[0] - wrist[0], p[1] - wrist[1])
        if not ARC_INNER <= r <= reach + CLUB_TOE + ARC_MARGIN:
            continue
        a = club_angle(wrist, p)
        if not lo <= a <= hi:
            continue
        if club_yaw is not None and abs(a - club_yaw) < CLUB_SELF_ANGLE:
            continue                                # the club itself
        out.append(p)
    return out


def check(result, club_model, lidar_points, from_yaw, to_yaw, club_yaw=None,
          ball_tol=BALL_TOL, odom_tol=ODOM_TOL):
    """Problems (strings; [] = fine to swing) for an approach.AlignResult,
    the club, and lidar returns in base_link (None = no scan)."""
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
        bad = arc_intrusions(lidar_points, wrist, reach, from_yaw, to_yaw, club_yaw)
        if bad:
            near = min(bad, key=lambda p: math.hypot(p[0] - wrist[0], p[1] - wrist[1]))
            problems.append(f'{len(bad)} lidar returns in the swing arc (nearest at '
                            f'({near[0]:.2f}, {near[1]:.2f}) in base_link)')
    return problems


# --- With ROS ---

def make_check(node, result, club_model=None, on_scan=None):
    """A function for swing.swing(check=...): runs check() with the latest scan
    (needs goal.setup(node)), logs the problems, and returns True if there are
    none. The club is lowered at the backswing when the swing calls it.
    on_scan(points, problems): called with the scan used (for the log)."""
    def run():
        from mini_golf.manipulation import arm, club, swing
        from mini_golf.perception import target_detector
        model = club.CLUB if club_model is None else club_model
        pts, _, _ = target_detector.lidar_points(node, 'base_link')
        joints = arm.joint_positions(node) or {}
        problems = check(result, model, pts, swing.BACKSWING_YAW, swing.IMPACT_YAW,
                         club_yaw=joints.get('joint_wrist_yaw'))
        log = node.get_logger()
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
