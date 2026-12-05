"""The fake head camera and lidar.

render_camera(world, base_to_camera) draws what the head camera sees, as the
real one delivers it: a raw 424 x 240 colour image and a matching depth image
(uint16 mm, 0 = no reading), in the camera_color_optical_frame (which already
includes the camera being mounted on its side). The floor and walls are ray-cast;
the ball, the pin and round boxes are drawn with a depth buffer. Colours are
chosen so only the ball and the pin look white to the detectors.

lidar_ranges(world) gives the 720 ranges of a full turn of the backwards-facing
lidar, 17 cm up: walls, round boxes and the pin at that height.
"""
import math

import numpy as np

from mini_golf.devtools.sim import robot_model as rm
from mini_golf.devtools.sim.world import BALL_RADIUS, pin_radius

FLOOR_BGR = (60, 60, 60)
WALL_BGR = (170, 165, 160)     # light grey, not white to the detector
WHITE_BGR = (245, 245, 245)
BOX_BGR = (60, 90, 140)
WALL_HEIGHT = 2.5
MIN_DEPTH, MAX_DEPTH = 0.28, 10.0
DEPTH_NOISE = 0.002            # m at 1 m (grows with distance squared)
LIDAR_BEAMS = 720
LIDAR_MAX = 12.0

_v, _u = np.mgrid[0:rm.IMAGE_H, 0:rm.IMAGE_W].astype(float)
_RAYS = np.stack([(_u - rm.CX) / rm.FX, (_v - rm.CY) / rm.FY, np.ones_like(_u)])   # z_cam = 1


def render_camera(world, base_to_camera, rng=None):
    """(bgr uint8 H x W x 3, depth uint16 H x W) of what the camera sees."""
    snap = world.snapshot()
    world_to_base = rm.pose_matrix(*snap['base'])
    cam = world_to_base @ base_to_camera                 # world <- camera
    origin, R = cam[:3, 3], cam[:3, :3]
    dirs = np.tensordot(R, _RAYS, axes=1)                # world direction per pixel (z_cam = 1)
    zbuf = np.full((rm.IMAGE_H, rm.IMAGE_W), np.inf)
    bgr = np.zeros((rm.IMAGE_H, rm.IMAGE_W, 3), np.uint8)

    # floor
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(dirs[2] < -1e-6, -origin[2] / dirs[2], np.inf)
    _paint(bgr, zbuf, t, FLOOR_BGR)
    # walls (the room's four sides, seen from inside)
    x0, x1, y0, y1 = snap['room']
    for axis, value in ((0, x0), (0, x1), (1, y0), (1, y1)):
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (value - origin[axis]) / dirs[axis]
        hit = origin[:, None, None] + dirs * t
        ok = (t > 0) & (hit[2] >= 0) & (hit[2] <= WALL_HEIGHT)
        _paint(bgr, zbuf, np.where(ok, t, np.inf), WALL_BGR)

    world_to_cam = np.linalg.inv(cam)
    for bx, by, br, bh in snap['boxes']:
        _draw_points(bgr, zbuf, world_to_cam, _cylinder_points(bx, by, lambda z, r=br: r, bh), BOX_BGR)
    if snap['pin'] is not None:
        _draw_points(bgr, zbuf, world_to_cam, _cylinder_points(snap['pin'][0], snap['pin'][1],
                                                               pin_radius, 0.381), WHITE_BGR)
    if snap['ball'] is not None:
        _draw_ball(bgr, zbuf, world_to_cam, snap['ball'][:2])

    depth = zbuf.copy()
    if rng is not None:
        noise = rng.normal(0, 1, depth.shape) * DEPTH_NOISE * np.minimum(depth, MAX_DEPTH) ** 2
        depth = depth + np.where(np.isfinite(depth), noise, 0)
    depth = np.where((depth >= MIN_DEPTH) & (depth <= MAX_DEPTH), depth * 1000.0, 0)
    return bgr, depth.astype(np.uint16)


def _paint(bgr, zbuf, t, colour):
    nearer = t < zbuf
    zbuf[nearer] = t[nearer]
    bgr[nearer] = colour


def _cylinder_points(x, y, radius, height, dz=0.006, n=64):
    zs = np.arange(0.0, height, dz)
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    r = np.array([radius(z) for z in zs])[:, None]
    px = x + r * np.cos(a)[None, :]
    py = y + r * np.sin(a)[None, :]
    pz = np.repeat(zs[:, None], n, axis=1)
    top_r = np.linspace(0, radius(height - dz), 6)[:, None]
    tx, ty = x + top_r * np.cos(a)[None, :], y + top_r * np.sin(a)[None, :]
    return np.concatenate([np.stack([px.ravel(), py.ravel(), pz.ravel()]),
                           np.stack([tx.ravel(), ty.ravel(), np.full(tx.size, height)])], axis=1)


def _draw_points(bgr, zbuf, world_to_cam, pts, colour):
    p = world_to_cam[:3, :3] @ pts + world_to_cam[:3, 3:4]
    keep = p[2] > 0.05
    p = p[:, keep]
    u = rm.FX * p[0] / p[2] + rm.CX
    v = rm.FY * p[1] / p[2] + rm.CY
    order = np.argsort(-p[2])                            # far first, so near points win
    u, v, z = u[order], v[order], p[2][order]
    splat = np.maximum(1, np.ceil(rm.FX * 0.008 / z)).astype(int)
    for r in np.unique(splat):
        sel = splat == r
        for du in range(-r + 1, r):
            for dv in range(-r + 1, r):
                uu = np.round(u[sel] + du).astype(int)
                vv = np.round(v[sel] + dv).astype(int)
                zz = z[sel]
                ok = (uu >= 0) & (uu < rm.IMAGE_W) & (vv >= 0) & (vv < rm.IMAGE_H)
                uu, vv, zz = uu[ok], vv[ok], zz[ok]
                nearer = zz < zbuf[vv, uu]
                zbuf[vv[nearer], uu[nearer]] = zz[nearer]
                bgr[vv[nearer], uu[nearer]] = colour


def _draw_ball(bgr, zbuf, world_to_cam, xy):
    c = world_to_cam @ np.array([xy[0], xy[1], BALL_RADIUS, 1.0])
    if c[2] <= 0.05:
        return
    u = rm.FX * c[0] / c[2] + rm.CX
    v = rm.FY * c[1] / c[2] + rm.CY
    r = rm.FX * BALL_RADIUS / c[2]
    u0, u1 = int(max(0, math.floor(u - r - 1))), int(min(rm.IMAGE_W, math.ceil(u + r + 2)))
    v0, v1 = int(max(0, math.floor(v - r - 1))), int(min(rm.IMAGE_H, math.ceil(v + r + 2)))
    if u0 >= u1 or v0 >= v1:
        return
    vv, uu = np.mgrid[v0:v1, u0:u1]
    d2 = ((uu - u) ** 2 + (vv - v) ** 2) / max(r * r, 1e-9)
    inside = d2 <= 1.0
    z = c[2] - BALL_RADIUS * np.sqrt(np.clip(1 - d2, 0, 1))  # sphere's front surface
    nearer = inside & (z < zbuf[v0:v1, u0:u1])
    zbuf[v0:v1, u0:u1][nearer] = z[nearer]
    bgr[v0:v1, u0:u1][nearer] = WHITE_BGR


def lidar_ranges(world):
    """Ranges (m, inf = nothing) for LIDAR_BEAMS beams from angle -pi, in the laser frame."""
    snap = world.snapshot()
    laser = rm.pose_matrix(*snap['base']) @ rm.LASER
    ox, oy = laser[0, 3], laser[1, 3]
    yaw = math.atan2(laser[1, 0], laser[0, 0])
    a = -math.pi + np.arange(LIDAR_BEAMS) * (2 * math.pi / LIDAR_BEAMS)
    dx, dy = np.cos(yaw + a), np.sin(yaw + a)
    best = np.full(LIDAR_BEAMS, np.inf)
    x0, x1, y0, y1 = snap['room']
    with np.errstate(divide='ignore', invalid='ignore'):
        for t in ((x0 - ox) / dx, (x1 - ox) / dx, (y0 - oy) / dy, (y1 - oy) / dy):
            best = np.where((t > 0) & (t < best), t, best)
    circles = [(bx, by, br) for bx, by, br, bh in snap['boxes'] if bh > rm.LASER[2, 3]]
    if snap['pin'] is not None:
        circles.append((snap['pin'][0], snap['pin'][1], pin_radius(rm.LASER[2, 3])))
    for cx, cy, r in circles:
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - r * r)
        with np.errstate(invalid='ignore'):
            t = np.where(disc >= 0, -b - np.sqrt(np.maximum(disc, 0)), np.inf)
        best = np.where((t > 0) & (t < best), t, best)
    return np.where(best <= LIDAR_MAX, best, np.inf)
