"""Nav2 path planning only, on the WVH map: no robot, no simulator, nothing moves.

    ros2 launch ~/mini_golf/launch/plan_only.launch.py [use_rviz:=true]

Then ask for paths with scripts/plan_path.py or scripts/run_planning_cases.py.
With use_rviz:=true, RViz opens (config/rviz/plan_only.rviz) for
plan_path.py --interactive: set the start and goal by clicking. Do not run this
at the same time as mini_golf_nav.launch.py (both publish /map and TF).

Starts the same map, keepout zones and planner (NavFn + global costmap) as
mini_golf_nav.launch.py, with the same params file except:
  * the spatio-temporal voxel layer (head depth camera) is removed, as there is
    no camera here (and the plugin isn't installed on every machine);
  * the robot's pose is not from a driver/AMCL: map->odom is fixed (identity)
    and plan_path.py publishes odom->base_link at the start pose.
The lidar (base_link->laser) is placed as in the Stretch 3 URDF so fake scans
from plan_path.py are seen exactly as real ones would be.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'src'))
from mini_golf import paths  # noqa: E402
from mini_golf.robot_specs import LIDAR_X, LIDAR_YAW, LIDAR_Z  # noqa: E402

WVH_MAP = paths.WVH_MAP
KEEPOUT_MAP = paths.WVH_KEEPOUT_MAP
PARAMS = paths.NAV2_PARAMS
RVIZ_CONFIG = paths.PLAN_ONLY_RVIZ


def _raw_scan(params):
    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters']['obstacle_layer']['scan']['topic'] = '/scan'


def launch_setup(context):
    map_file = LaunchConfiguration('map').perform(context)
    params_file = paths.without_depth_camera(LaunchConfiguration('params_file').perform(context),
                                             'mini_golf_plan_only_')
    # The fake lidar (devtools/planning.py) publishes straight to /scan, with no
    # laser filter running, so the costmaps read /scan here.
    params_file = paths.rewrite_params(params_file, _raw_scan, 'mini_golf_plan_only_scan_')
    nodes = ['map_server', 'keepout_mask_server', 'costmap_filter_info_server', 'planner_server']
    actions = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[params_file, {'yaml_filename': map_file}]),
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server',
             output='screen', parameters=[params_file, {'yaml_filename': KEEPOUT_MAP}],
             remappings=[('/map', '/keepout_mask')]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='costmap_filter_info_server', output='screen',
             parameters=[params_file, {'type': 0, 'filter_info_topic': '/costmap_filter_info',
                                       'mask_topic': '/keepout_mask',
                                       'base': 0.0, 'multiplier': 1.0}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params_file]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_planning', output='screen',
             parameters=[{'autostart': True, 'node_names': nodes, 'bond_timeout': 10.0}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_to_laser',
             arguments=['--x', str(LIDAR_X), '--z', str(LIDAR_Z), '--yaw', str(LIDAR_YAW),
                        '--frame-id', 'base_link', '--child-frame-id', 'laser']),
    ]
    if LaunchConfiguration('use_rviz').perform(context) == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', RVIZ_CONFIG]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=WVH_MAP, description='Map yaml file'),
        DeclareLaunchArgument('params_file', default_value=PARAMS, description='Nav2 params'),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false'],
                              description='Open RViz for plan_path.py --interactive'),
        OpaqueFunction(function=launch_setup),
    ])
