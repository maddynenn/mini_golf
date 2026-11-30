"""Where the repo's folders and files are.

Worked out from this file's location, so the code runs from any clone
location, not only ~/mini_golf.
"""
import os

SRC_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(SRC_DIR)

CONFIG_DIR = os.path.join(REPO_ROOT, 'config')
NAV2_PARAMS = os.path.join(CONFIG_DIR, 'nav2_params.yaml')
PLAN_ONLY_RVIZ = os.path.join(CONFIG_DIR, 'rviz', 'plan_only.rviz')

MAPS_DIR = os.path.join(REPO_ROOT, 'assets', 'maps')
WVH_MAP = os.path.join(MAPS_DIR, 'WVH_edit.yaml')
WVH_KEEPOUT_MAP = os.path.join(MAPS_DIR, 'WVH_keepout.yaml')
SIM_MAP = os.path.join(MAPS_DIR, 'sim_open_world_table.yaml')

# Everything the code writes (gitignored)
OUTPUT_DIR = os.path.join(REPO_ROOT, 'output')
DEBUG_DIR = os.path.join(OUTPUT_DIR, 'debug')          # camera debug images
PLANNING_DIR = os.path.join(OUTPUT_DIR, 'planning')    # path-planning pictures
