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
