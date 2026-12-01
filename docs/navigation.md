# Navigation: drive to a point on the map

Give the robot `(x, y, yaw)` in the WVH map frame and it drives there:

1. **Nav2** plans a path and follows it with Regulated Pure Pursuit, avoiding
   obstacles the lidar sees (including ones not on the map). It stops within
   0.15 m / 0.25 rad of the goal.
2. **Final approach** (`final_approach.py`) drives the last few cm and turns to
   the goal yaw. It stops and waits if something is in the way, and gives up
   after 10 s.
3. The result is checked against **±5 cm / ±3°** of where AMCL thinks the robot
   is. If it's outside that, the final approach is repeated (up to 3 times).

**Steps 2 and 3 are currently switched off.** On the robot the final approach
drove away from the goal, so `USE_FINAL_APPROACH = False` in
`src/mini_golf/navigation/goal.py`. With it off, `go_to()` stops after Nav2 and
logs how far from the goal it ended up. Turn it back on there once it's fixed.

The full shot (`scripts/play.py`) uses this to drive to the spot behind the
ball (see `src/mini_golf/game/shot.py`).

## Running it

```bash
# Terminal 1: driver, lidar, AMCL, Nav2, RViz
source ~/ament_ws/install/setup.bash
ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py

# In RViz: "2D Pose Estimate" -> click and drag where the robot actually is.
# Check the laser scan lines up with the map walls before sending goals.

# Terminal 2: send a goal (map frame: metres, metres, radians)
source ~/ament_ws/install/setup.bash
python3 ~/mini_golf/scripts/go_to_goal.py X Y YAW
```

To find a goal's coordinates, hover over a free spot in RViz (shown at the
bottom of the window) or use "Publish Point".

Exit code 0 means the goal was reached. Ctrl-C cancels the goal and stops the base.
Stow the arm before driving: Nav2 plans with the base footprint only.

From Python (`node` is a running `HelloNode`; see `scripts/go_to_goal.py`):

```python
from mini_golf.navigation import goal
goal.setup(node)
ok = goal.go_to(node, x, y, yaw)
pose = goal.map_pose(node)        # (x, y, yaw) in the map frame, or None
```

Launch options: `map:=<yaml>`, `params_file:=<yaml>`, `use_rviz:=false`,
`use_sim:=true` (MuJoCo simulator, see below), `use_depth_camera:=true`.

The head depth camera's obstacle layer is **off by default**: with the club in the
gripper, the camera sees the club beside the robot and marks it as an obstacle
under the robot, so Nav2 aborts with "collision ahead". Only the lidar (0.17 m up)
marks obstacles then, plus the golf ball (`navigation/ball_obstacle.py`). Use
`use_depth_camera:=true` only with the arm stowed and no club.

## Files

| File | What it is |
|---|---|
| `src/mini_golf/navigation/goal.py` | `go_to()`: Nav2 goal, final approach, lidar stop check, accuracy check; `map_pose()` |
| `src/mini_golf/navigation/final_approach.py` | The final-approach controller (no ROS, unit tested). Tolerances, speeds and gains at the top |
| `src/mini_golf/navigation/base.py` | Small moves sent straight to `/stretch/cmd_vel`: `turn_in_place()`, `stop_base()` (used by the ball search) |
| `scripts/go_to_goal.py` | Command line tool |
| `launch/mini_golf_nav.launch.py` | Starts everything. Based on the starter repo's navigation launch files |
| `config/nav2_params.yaml` | Nav2 params (copy of the starter's `nav2_voxel_params.yaml`, changes below) |
| `assets/maps/` | WVH map + keepout zones, and the simulator's map (copies from the starter repo) |
| `tests/test_final_approach.py`, `tests/test_path_blocked.py` | Unit tests: `cd ~/mini_golf && python3 -m pytest` (after sourcing ROS) |

Testing path planning without a robot: see [path_planning.md](path_planning.md).
Step-by-step checks on the robot: see [robot_testing.md](robot_testing.md).

## Changes from the starter repo (parcs_stretch_nav2_WVH)

- **Controller:** DWB replaced by Regulated Pure Pursuit, `desired_linear_vel`
  0.2 m/s (starter max was 0.3). In `config/nav2_params.yaml`, `controller_server.FollowPath`.
- **Goal tolerance:** `xy_goal_tolerance` 0.25 -> 0.15 m. Yaw stays 0.25 rad.
- **cmd_vel remap:** Nav2 publishes on `/cmd_vel` but the Stretch driver listens on
  `/stretch/cmd_vel`. The starter had this remap commented out; the launch file adds it.
- **Removed:** joystick teleop and the SLAM option. Everything else (AMCL, costmaps,
  3D obstacle layer, keepout zones, planner, recovery behaviours) is the same.

## Tuning

Constants are at the top of the files. Restart the script after editing; the
launch doesn't need restarting (except for `config/nav2_params.yaml`).

| What you see | Change |
|---|---|
| `Nav2 failed (status 6)` | Nav2 aborted: goal blocked/unreachable or robot stuck; check RViz |
| `Robot pose is ... s old` / `No map -> base_link transform` | Localization or driver stopped; check terminal 1 |
| Drives too slowly / too fast | `desired_linear_vel` in `config/nav2_params.yaml` (restart the launch) |

Only when the final approach is switched on (`USE_FINAL_APPROACH = True`):

| What you see | Change |
|---|---|
| Robot hums or sits still during small corrections | Raise `MIN_V` / `MIN_W` in `final_approach.py` |
| Overshoots or wobbles back and forth near the goal | Lower `K_V` / `K_W`, or `MAX_V` / `MAX_W` in `final_approach.py` |
| `Obstacle in the way, waiting` with nothing there | Lower `STOP_DIST` / `STOP_HALF_WIDTH` in `goal.py` |
| `Final approach timed out` | Robot moving too slowly: raise `MIN_V` / `MIN_W` |
| `Not within 5 cm / 3 deg after 3 attempts` | Note the numbers in the `Final approach N` lines and report them |

## Testing status

- **Unit tests:** pass (final approach against a simulated base, including slow and
  noisy; lidar stop zone with the real lidar's backwards mounting).
- **Simulator:** Nav2 + Regulated Pure Pursuit reached a goal 0.85 m away
  (64 s). The final approach could **not** be tested there: the simulated base only
  achieves ~11–15% of small commanded speeds, so it timed out.
- **Real robot:** the final approach drove away from the goal, so it is switched
  off (see above). See [robot_testing.md](robot_testing.md) for the checks to run.

Simulator (testing only, needs the starter repo's `parcs_stretch_nav2` package
built in `~/ament_ws`; uses the simulator's small map, not WVH):

```bash
ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py use_sim:=true
python3 ~/mini_golf/scripts/go_to_goal.py 0.6 0.6 1.57
```
