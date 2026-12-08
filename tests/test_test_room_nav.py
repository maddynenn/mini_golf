"""Tests for Nav2 in the test room (N1): the params rewrite, the launch file's
use_map:=false, and choosing the driver."""
import importlib.util
import os

from types import SimpleNamespace

import pytest
import yaml

from mini_golf import paths

REPO = os.path.join(os.path.dirname(__file__), '..')


def load_params():
    with open(paths.NAV2_PARAMS) as f:
        return yaml.safe_load(f)


def test_test_room_changes_drop_the_map_and_keepout():
    params = load_params()
    paths.test_room_changes(params)
    g = params['global_costmap']['global_costmap']['ros__parameters']
    assert 'static_layer' not in g['plugins'] and 'static_layer' not in g
    assert g['rolling_window'] is True and g['width'] == g['height'] == 20
    assert 'obstacle_layer' in g['plugins'] and 'inflation_layer' in g['plugins']
    assert 'ball' in g['obstacle_layer']['observation_sources']      # the marked ball still counts
    for name in ('local_costmap', 'global_costmap'):
        c = params[name][name]['ros__parameters']
        assert 'filters' not in c and 'keepout_filter' not in c
    assert g['global_frame'] == 'map'                                  # = odom (static TF)


def test_for_test_room_writes_a_loadable_file():
    out = paths.for_test_room(paths.NAV2_PARAMS, 'test_n1_')
    try:
        with open(out) as f:
            g = yaml.safe_load(f)['global_costmap']['global_costmap']['ros__parameters']
        assert g['rolling_window'] is True
    finally:
        os.remove(out)


def test_uses_nav2():
    course = pytest.importorskip('mini_golf.game.course')
    assert course.uses_nav2(use_map=True, driver='odom_drive')
    assert course.uses_nav2(use_map=False, driver='nav2')
    assert not course.uses_nav2(use_map=False, driver='odom_drive')
    assert course.TEST_ROOM_DRIVER in course.TEST_ROOM_DRIVERS


def launch_actions(**args):
    """The actions launch_setup() makes for these launch arguments (nothing is started)."""
    pytest.importorskip('launch')
    pytest.importorskip('ament_index_python')
    from launch import LaunchContext
    spec = importlib.util.spec_from_file_location('nav_launch', os.path.join(REPO, 'launch', 'mini_golf_nav.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    defaults = {'map': mod.WVH_MAP, 'params_file': mod.PARAMS, 'use_rviz': 'false',
                'use_depth_camera': 'false', 'use_sim': 'false', 'use_mujoco_viewer': 'false',
                'use_map': 'true'}
    defaults.update(args)
    ctx.launch_configurations.update(defaults)
    try:
        return mod.launch_setup(ctx)
    except Exception as e:          # a package the launch needs isn't installed here
        pytest.skip(f'launch file needs: {e}')


def _text(v):
    """A launch value (a string, or a list of TextSubstitutions) as text."""
    if isinstance(v, (list, tuple)):
        return ''.join(getattr(x, 'text', str(x)) for x in v)
    return str(v)


def describe(actions):
    """File names of the included launch files and names of the nodes."""
    out = []
    for a in actions:
        src = getattr(a, 'launch_description_source', None)
        if src is not None:
            loc = getattr(src, '_LaunchDescriptionSource__location', None)   # before it runs
            out.append(os.path.basename(_text(loc if loc is not None else src.location)))
        else:
            out.append(_text(getattr(a, '_Node__node_name', '')))   # set before the node runs
    return out


def test_launch_with_the_map_has_amcl_and_keepout():
    names = describe(launch_actions(use_map='true'))
    assert 'localization_launch.py' in names
    assert 'keepout_mask_server' in names and 'map_to_odom' not in names


def test_launch_without_the_map_has_a_static_map_to_odom_and_no_amcl():
    names = describe(launch_actions(use_map='false'))
    assert 'localization_launch.py' not in names
    assert 'map_to_odom' in names and 'keepout_mask_server' not in names
    assert 'planner_server' in names and 'controller_server' in names


def test_stop_base_after_ros_has_shut_down_does_not_raise():
    base = pytest.importorskip('mini_golf.navigation.base')

    def dead(msg):
        raise RuntimeError("Failed to publish: publisher's context is invalid")
    node = SimpleNamespace(nav_cmd_vel=SimpleNamespace(publish=dead))
    base.stop_base(node)                                   # returns quietly
