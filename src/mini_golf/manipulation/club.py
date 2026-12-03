"""Where the club head is at impact, for any arm extension.

    club_head_at_impact(extension)   (x, y) in base_link of the ball's centre when
                                     the club face touches it (wrist yaw 0, swing height)
    extension_for_offset(y)          the extension that puts the club head at
                                     base_link y (out to the right is negative)
    FACE_ANGLE                       direction the club face pushes the ball
                                     (rad in base_link, 0 = forward), or None

Measured on the robot with scripts/measure_club.py, which writes config/club.yaml
(a straight line is fitted through the measured points). Without that file, the
formula from the hand measurements in robot_specs.py is used: the club head is
CLUB_REACH beyond the end of the arm, on the robot's right side, at x = GRASP_X.
"""
import os

import numpy as np
import yaml

from mini_golf import paths
from mini_golf.robot_specs import ARM_END_OUT_AT_NO_EXTENSION, CLUB_REACH, GRASP_X

EXTENSION_MIN = 0.0         # m, wrist_extension range (Stretch 3 arm: 0 .. ~0.52)
EXTENSION_MAX = 0.5


def formula_point(extension):
    """(x, y) from the hand measurements (robot_specs), no calibration."""
    return (GRASP_X, -(ARM_END_OUT_AT_NO_EXTENSION + extension + CLUB_REACH))


class ClubModel:
    """Straight-line fit of the club head's (x, y) at impact against arm extension."""

    def __init__(self, points=(), face_angle=None):
        """points: [(extension, x, y), ...] measured; face_angle: rad or None."""
        self.points = [tuple(float(c) for c in p) for p in points]
        self.face_angle = None if face_angle is None else float(face_angle)
        e0 = 0.2
        fx0, fy0 = formula_point(e0)
        if len(self.points) >= 2:
            e, x, y = (np.array(c) for c in zip(*self.points))
            self.bx, self.ax = np.polyfit(e, x, 1)
            self.by, self.ay = np.polyfit(e, y, 1)
        elif len(self.points) == 1:                      # one point: the formula's slopes
            e, x, y = self.points[0]
            self.bx, self.by = 0.0, -1.0
            self.ax, self.ay = x, y + e
        else:
            self.bx, self.by = 0.0, -1.0
            self.ax, self.ay = fx0, fy0 + e0

    @property
    def measured(self):
        return bool(self.points)

    def head(self, extension):
        return (float(self.ax + self.bx * extension), float(self.ay + self.by * extension))

    def extension_for(self, y):
        """Extension (clamped to the arm's range) that puts the club head at base_link y."""
        e = (y - self.ay) / self.by
        return float(min(max(e, EXTENSION_MIN), EXTENSION_MAX))


def load(path=paths.CLUB_FILE):
    """ClubModel from config/club.yaml, or the formula if the file doesn't exist."""
    if not os.path.exists(path):
        return ClubModel()
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    points = [(p['extension'], p['x'], p['y']) for p in data.get('impact_points', [])]
    return ClubModel(points, data.get('face_angle'))


def save(model, path=paths.CLUB_FILE, note=''):
    """Write model's measured points and face angle to path (config/club.yaml)."""
    lines = ['# Club head at impact (wrist yaw 0, swing height), in base_link (m):',
             '# where the ball\'s centre is when the club face touches it.',
             '# Written by scripts/measure_club.py' + (f' ({note})' if note else '') + '.',
             '# manipulation/club.py fits a straight line through these points.',
             'impact_points:']
    lines += [f'  - {{extension: {e:.3f}, x: {x:.4f}, y: {y:.4f}}}' for e, x, y in model.points]
    if model.face_angle is not None:
        lines += ['# Direction the club face pushes the ball (rad in base_link, 0 = forward).',
                  f'face_angle: {model.face_angle:.4f}']
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def head_from_ball(ball_xy, ahead=0.0):
    """Club head at impact (x, y) from a ball measured `ahead` m in front (+x of
    base_link) of where it would touch the middle of the club face. measure_club.py
    puts the ball there because the robot blocks the camera's view of a ball
    touching the club. ahead=0: the ball touches the face."""
    return (float(ball_xy[0]) - ahead, float(ball_xy[1]))


def face_angle_from(middle, along):
    """Push direction (rad, base_link) of a club face, from the ball touching its
    middle and then slid along it (both (x, y)): perpendicular to the face, the
    one pointing forward (+x)."""
    dx, dy = along[0] - middle[0], along[1] - middle[1]
    a = np.arctan2(dy, dx) + np.pi / 2
    if np.cos(a) < 0:
        a += np.pi
    return float(np.arctan2(np.sin(a), np.cos(a)))


CLUB = load()
FACE_ANGLE = CLUB.face_angle


def club_head_at_impact(extension):
    return CLUB.head(extension)


def extension_for_offset(y):
    return CLUB.extension_for(y)
