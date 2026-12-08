"""Where the repo's folders and files are.

Worked out from this file's location, so the code runs from any clone
location, not only ~/mini_golf.
"""
import os
import tempfile

import yaml

SRC_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(SRC_DIR)

CONFIG_DIR = os.path.join(REPO_ROOT, 'config')
NAV2_PARAMS = os.path.join(CONFIG_DIR, 'nav2_params.yaml')
PLAN_ONLY_RVIZ = os.path.join(CONFIG_DIR, 'rviz', 'plan_only.rviz')
COURSE_FILE = os.path.join(CONFIG_DIR, 'course.yaml')
CLUB_FILE = os.path.join(CONFIG_DIR, 'club.yaml')              # written by scripts/measure_club.py
SWING_CALIBRATION_FILE = os.path.join(CONFIG_DIR, 'swing_calibration.yaml')  # scripts/calibrate_swing.py

MAPS_DIR = os.path.join(REPO_ROOT, 'assets', 'maps')
WVH_MAP = os.path.join(MAPS_DIR, 'WVH_edit.yaml')
WVH_KEEPOUT_MAP = os.path.join(MAPS_DIR, 'WVH_keepout.yaml')
SIM_MAP = os.path.join(MAPS_DIR, 'sim_open_world_table.yaml')

# Everything the code writes (gitignored)
OUTPUT_DIR = os.path.join(REPO_ROOT, 'output')
DEBUG_DIR = os.path.join(OUTPUT_DIR, 'debug')          # camera debug images
PLANNING_DIR = os.path.join(OUTPUT_DIR, 'planning')    # path-planning pictures
CALIBRATION_DIR = os.path.join(OUTPUT_DIR, 'calibration')  # swing calibration data
GAMES_DIR = os.path.join(OUTPUT_DIR, 'games')            # game logs (game/record.py)
LOGS_DIR = os.path.join(OUTPUT_DIR, 'logs')              # every script's full log (ros_utils.QuietLogger)


def resolve(path, output=False):
    """A path typed on a script's command line. Relative paths are tried from the
    current folder first, then from the repo root, so output/games/... works from
    any folder. output=True: a file to write; it goes under the repo root unless
    its folder exists from the current one."""
    path = os.path.expanduser(path)
    if os.path.isabs(path):
        return path
    here = os.path.dirname(path) if output else path
    if os.path.exists(here or '.'):
        return path
    return os.path.join(REPO_ROOT, path)


def rewrite_params(params_file, edit, prefix):
    """Copy of a Nav2 params file with edit(params) applied, written to a temp file.

    edit gets the loaded YAML (a dict) and changes it in place. Returns the new
    file's path (in /tmp, named prefix*.yaml). Used by the launch files to
    adjust config/nav2_params.yaml without keeping a second copy of it.
    """
    with open(params_file) as f:
        params = yaml.safe_load(f)
    edit(params)
    out = tempfile.NamedTemporaryFile('w', prefix=prefix, suffix='.yaml', delete=False)
    with out:
        yaml.safe_dump(params, out, sort_keys=False)
    return out.name


def without_depth_camera(params_file, prefix):
    """Copy of the Nav2 params with the depth-camera voxel layer (stvl_layer)
    removed from both costmaps, so only the lidar marks obstacles. Temp file."""
    def remove_voxel_layer(params):
        for name in ('local_costmap', 'global_costmap'):
            costmap = params[name][name]['ros__parameters']
            costmap['plugins'] = [p for p in costmap['plugins'] if p != 'stvl_layer']
            costmap.pop('stvl_layer', None)
    return rewrite_params(params_file, remove_voxel_layer, prefix)


TEST_ROOM_COSTMAP_SIZE = 20.0   # m, the global costmap's rolling window with no map


def test_room_changes(params, size=TEST_ROOM_COSTMAP_SIZE):
    """Edit Nav2 params (a dict, in place) for the test room: no map. The global
    costmap loses its static (map) layer and becomes a size x size m rolling
    window round the robot; neither costmap uses the WVH keepout zones. The
    map frame is the odom frame (the launch file publishes an identity
    map -> odom transform), so goals in odom work as they are."""
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        costmap.pop('filters', None)
        costmap.pop('keepout_filter', None)
    g = params['global_costmap']['global_costmap']['ros__parameters']
    g['plugins'] = [p for p in g['plugins'] if p != 'static_layer']
    g.pop('static_layer', None)
    g['rolling_window'] = True
    g['width'] = g['height'] = int(size)
    g['track_unknown_space'] = False      # unseen space is free (there is no map to say otherwise)


def for_test_room(params_file, prefix):
    """Copy of the Nav2 params with test_room_changes() applied (temp file)."""
    return rewrite_params(params_file, test_room_changes, prefix)
