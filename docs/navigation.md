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

The full shot (`scripts/play.py`) uses this on the real course
(`use_map: true` in `config/course.yaml`) to drive to the spot beside the ball,
facing the target (see `src/mini_golf/game/shot.py`). On the way, the ball is
marked on Nav2's costmaps so the robot drives around it (see
[The golf ball](#the-golf-ball)). Before playing, `play.py` checks the robot is
localized (see [Localization check](#localization-check)).

In **test mode** (`use_map: false`) none of this is used: the robot drives on
wheel odometry instead (see [Test mode](#test-mode-no-map)).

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
Nav2 plans with the base footprint only, so the club must not stick out while
driving. `go_to()`, `odom_drive.go_to()` and `base.turn_in_place()` all call
`navigation/drive_guard.py` first: if the arm is tucked (club high and inside,
`arm.tuck()`) or stowed, they drive; otherwise they tuck it first. If
`/joint_states` hasn't arrived they don't drive at all.

To check the robot is localized before sending goals (exit code 0 = localized):

```bash
python3 ~/mini_golf/scripts/check_localization.py
```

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

## The golf ball

The ball is too low for the lidar and for the camera layer's
`min_obstacle_height` (0.2 m), so Nav2 can't see it and would plan straight
through it. While `shot.line_up_with_ball()` drives, `navigation/ball_obstacle.py`
publishes the detected ball as a small point cloud on `/ball_obstacle` (twice a
second). Both costmaps read it (the `ball` source of `obstacle_layer` in
`config/nav2_params.yaml`), and inflation keeps the robot's centre at least its
radius (0.27 m) from it. Publishing stops when the drive ends; the lidar then
clears the cell.

## Localization check

Everything on the real course (ball, target, where to stand) is in the map frame,
so a wrong AMCL pose sends the robot confidently to the wrong place.
`navigation/localization.py` projects the current lidar scan (`/scan_filtered`)
onto the map from AMCL's pose and checks that:

- at least 40% of the lidar points are within 0.10 m of a map wall (furniture that
  isn't on the map keeps it below 100% even when localized; lost is single digits);
- AMCL's own uncertainty is at most 0.25 m and 10°.

`scripts/check_localization.py` prints the numbers and `LOCALIZED` or
`NOT LOCALIZED`. `play.py` runs the same check and won't start if it fails. The
thresholds are at the top of `localization.py`.

## Test mode (no map)

With `use_map: false` in `config/course.yaml` (the default), for a room that
doesn't match the map:

- the ball is found in the `odom` frame, and the target is `target_from_start`
  (metres ahead and to the left of where the robot is when the script starts);
- `navigation/odom_drive.py` drives on wheel odometry: straight lines, turning in
  place first when pointing more than ~7° off. If the straight line would pass
  within 0.47 m of the ball, it adds one waypoint beside the ball to go around it;
- it stops within 4 cm and 2° of the target, at up to 0.15 m/s and 0.5 rad/s;
- the only obstacle check is the lidar stop zone in front (`goal.path_blocked`):
  it waits, and gives up after 10 s. There's no path planning, so keep the area clear.

Speeds, tolerances and the distance kept from the ball are at the top of
`odom_drive.py`. The navigation launch is still needed (driver, lidar).

### Nav2 in the test room (`use_map:=false`)

To plan round obstacles in the test room too, launch without the map and set
`test_room_driver: nav2` in `config/course.yaml`:

```bash
ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py use_map:=false
```

- No `map_server`, AMCL or keepout zones. A static identity `map` -> `odom`
  transform makes the map frame the odom frame, so positions in odom are Nav2
  goals as they are (`go_to_goal.py X Y YAW` takes odom coordinates).
- The global costmap is a 20 x 20 m rolling window round the robot, with only
  the lidar and the marked ball (`paths.test_room_changes`); the local costmap
  is as on the course.
- No 2D Pose Estimate is needed: the robot starts at the odom origin.
- `shot.line_up` then uses Nav2 (`course.uses_nav2()`), as on the course.

Not robot-tested yet (N1 in `PLAN.md`, session R2): check `go_to_goal.py`
plans round a box in the test room.

## Files

| File | What it is |
|---|---|
| `src/mini_golf/navigation/goal.py` | `go_to()`: Nav2 goal, final approach, lidar stop check, accuracy check; `map_pose()` |
| `src/mini_golf/navigation/final_approach.py` | The final-approach controller (no ROS, unit tested). Tolerances, speeds and gains at the top |
| `src/mini_golf/navigation/drive_guard.py` | Tucks the club before any drive; refuses to drive if the arm pose is unknown |
| `src/mini_golf/navigation/base.py` | Small moves sent straight to `/stretch/cmd_vel`: `turn_in_place()`, `stop_base()` (used by the ball search) |
| `src/mini_golf/navigation/ball_obstacle.py` | Publishes the ball on `/ball_obstacle` for the costmaps |
| `src/mini_golf/navigation/localization.py` | The localization check |
| `src/mini_golf/navigation/odom_drive.py` | Test mode: drive on wheel odometry, around the ball |
| `src/mini_golf/navigation/approach.py` | The precise approach (N4): `plan_correction()` (no ROS, unit tested) picks the next small move from the ball in `base_link`; `align()` measures and moves (position-mode base moves and the arm extension) until the ball is 20 cm in front of the club head, then makes the blind 20 cm forward. Tolerances at the top |
| `src/mini_golf/navigation/viewpoint.py` | `choose_viewpoint()`: where to stand to look for a ball that went out of sight (free for the base, reachable, 1–2.5 m away, clear line of sight on the obstacle map). No ROS, unit tested (`tests/test_viewpoint.py`); used by the search from a hint (P6 in `PLAN.md`) |
| `scripts/go_to_goal.py` | Command line tool |
| `scripts/check_localization.py` | Command line localization check |
| `launch/mini_golf_nav.launch.py` | Starts everything. Based on the starter repo's navigation launch files |
| `config/nav2_params.yaml` | Nav2 params (copy of the starter's `nav2_voxel_params.yaml`, changes below) |
| `assets/maps/` | WVH map + keepout zones, and the simulator's map (copies from the starter repo) |
| `tests/test_final_approach.py`, `tests/test_path_blocked.py`, `tests/test_geometry.py` | Unit tests: `cd ~/mini_golf && python3 -m pytest -q -p no:anyio` (after sourcing ROS) |

Testing path planning without a robot: see [path_planning.md](path_planning.md).
Step-by-step checks on the robot: see [robot_testing.md](robot_testing.md).

## Changes from the starter repo (parcs_stretch_nav2_WVH)

- **Controller:** DWB replaced by Regulated Pure Pursuit, `desired_linear_vel`
  0.2 m/s (starter max was 0.3). In `config/nav2_params.yaml`, `controller_server.FollowPath`.
- **Goal tolerance:** `xy_goal_tolerance` 0.25 -> 0.15 m. Yaw stays 0.25 rad.
- **cmd_vel remap:** Nav2 publishes on `/cmd_vel` but the Stretch driver listens on
  `/stretch/cmd_vel`. The starter had this remap commented out; the launch file adds it.
- **Lidar topic:** the costmaps read `/scan_filtered` instead of `/scan`. The raw scan
  sees the robot's own body; those points end up just outside the footprint, can't be
  cleared, and make Nav2 abort with "collision ahead" / "failed to make progress".
- **Golf ball:** an extra `ball` observation source in both costmaps' `obstacle_layer`
  (see [The golf ball](#the-golf-ball)).
- **Depth camera layer:** off by default (`use_depth_camera:=false`), see above.
- **Removed:** joystick teleop and the SLAM option. Everything else (AMCL, costmaps,
  keepout zones, planner, recovery behaviours) is the same.

## Tuning

Constants are at the top of the files. Restart the script after editing; the
launch doesn't need restarting (except for `config/nav2_params.yaml`).

| What you see | Change |
|---|---|
| `Nav2 failed (status 6)` | Nav2 aborted: goal blocked/unreachable or robot stuck; check RViz |
| `Robot pose is ... s old` / `No map -> base_link transform` | Localization or driver stopped; check terminal 1 |
| `NOT LOCALIZED` / `play.py`: `Not localized` | Set "2D Pose Estimate" in RViz again; the thresholds are at the top of `localization.py` |
| Nav2 aborts with `collision ahead` right after starting, with the club in the gripper | The depth camera layer is on: launch without `use_depth_camera:=true` |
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
