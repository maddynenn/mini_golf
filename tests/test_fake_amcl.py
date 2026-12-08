"""Tests for the simulator's fake AMCL and map (course mode)."""
import math

import pytest

fa = pytest.importorskip('mini_golf.devtools.sim.fake_amcl')
np = pytest.importorskip('numpy')


def test_to_world_undoes_the_estimates_error():
    err = (0.6, -0.4, 0.3)
    true = (1.2, -0.5, 0.7)
    est = fa.estimate(true, err)
    assert math.dist(est[:2], true[:2]) > 0.5
    back = fa.to_world(est, err)
    assert back == pytest.approx(true)
    assert fa.estimate(true, (0.0, 0.0, 0.0)) == pytest.approx(true)


def test_map_has_the_rooms_walls_and_free_floor_inside():
    room = (-1.0, 4.0, -1.5, 1.5)
    m = fa.map_message(room, None)
    g = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
    res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y

    def at(x, y):
        return g[int((y - oy) / res), int((x - ox) / res)]
    assert at(1.5, 0.0) == 0 and at(-1.0, 0.0) == 100 and at(4.0, 0.0) == 100 and at(1.5, 1.5) == 100
    assert at(-1.4, 0.0) == -1                            # outside the room: unknown


def test_the_localization_check_on_the_fake_map():
    """localization._evaluate with the fake map, a scan of the room, and AMCL
    right or off."""
    loc = pytest.importorskip('mini_golf.navigation.localization')
    world_mod = pytest.importorskip('mini_golf.devtools.sim.world')
    sensors = pytest.importorskip('mini_golf.devtools.sim.sensors')
    from sensor_msgs.msg import LaserScan
    w = world_mod.World(room=(-1.0, 5.0, -2.0, 2.0), robot=(0.5, 0.2, 0.3))
    scan = LaserScan()
    scan.angle_min, scan.angle_increment = -math.pi, 2 * math.pi / sensors.LIDAR_BEAMS
    scan.range_min, scan.range_max = 0.05, sensors.LIDAR_MAX
    scan.ranges = [float(r) for r in sensors.lidar_ranges(w)]
    m = fa.map_message(w.room, None)
    base = tuple(w.snapshot()['base'])
    good = fa.pose_message(fa.estimate(base, (0, 0, 0)), (0.03, 0.03, 0.03), None)
    bad = fa.pose_message(fa.estimate(base, (0.8, 0.3, 0.35)), (0.03, 0.03, 0.03), None)
    unsure = fa.pose_message(fa.estimate(base, (0, 0, 0)), (0.5, 0.5, 0.5), None)
    assert loc._evaluate({'map': m, 'scan': scan, 'amcl': good})[0]
    assert not loc._evaluate({'map': m, 'scan': scan, 'amcl': bad})[0]
    assert not loc._evaluate({'map': m, 'scan': scan, 'amcl': unsure})[0]
