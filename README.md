# mini_golf

A Stretch 3 robot that plays a modified game of mini golf. It homes itself and
gets its club ready. It then looks around with its head camera until it finds
the white golf ball. Next it drives (Nav2, on the WVH map) to the spot behind
the ball, facing the hole. Finally it swings the club with its wrist.

## Playing a shot

Every terminal needs `source ~/ament_ws/install/setup.bash` first.

```bash
# T1: driver, lidar, localization (AMCL), Nav2, RViz
ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py

# T2: head camera (needed to find the ball)
ros2 launch stretch_core d435i_low_resolution.launch.py

# RViz: "2D Pose Estimate" -> click where the robot is, drag the way it faces.
# Check the laser scan lines up with the map walls.

# T3: play
python3 ~/mini_golf/scripts/play.py
```

Don't also start `stretch_driver.launch.py`: the navigation launch already starts
the driver. Check the camera is up with `ros2 topic list | grep camera`.

The hole position is set in `config/course.yaml`. To read a point's coordinates,
use RViz "Publish Point" and run `ros2 topic echo /clicked_point --once`.

## Testing one part at a time

All of these need T1 (the navigation launch). The ones that look for the
ball also need T2 (the camera).

| Command | What it does |
|---|---|
| `python3 ~/mini_golf/scripts/run_startup.py` | Home, stow, claw open/close, arm up, club inside (only the driver is needed) |
| `python3 ~/mini_golf/scripts/run_detection.py` | Tilt the head down, save what the camera sees to `output/debug/`, print the ball position 5 times |
| `python3 ~/mini_golf/scripts/run_scan.py` | Look around (and turn the base) until the ball is found |
| `python3 ~/mini_golf/scripts/run_line_up.py [--ball X Y]` | Find the ball (or use the one given, map frame) and drive behind it facing the hole; no swing |
| `python3 ~/mini_golf/scripts/run_swing.py` | Only the swing, robot already next to the ball (only the driver is needed) |
| `python3 ~/mini_golf/scripts/go_to_goal.py X Y YAW` | Drive to a map pose (m, m, rad); exit code 0 = reached |

Without the robot:

| Command | What it does |
|---|---|
| `cd ~/mini_golf && python3 -m pytest` | Unit tests (after sourcing ROS) |
| `ros2 launch ~/mini_golf/launch/plan_only.launch.py [use_rviz:=true]` | Nav2 planner only, on the WVH map |
| `python3 ~/mini_golf/scripts/plan_path.py SX SY SYAW GX GY GYAW [--obstacle X Y R]` | Plan one path and save a picture to `output/planning/` (or `--interactive` in RViz) |
| `python3 ~/mini_golf/scripts/run_planning_cases.py` | A set of planning cases with PASS/FAIL checks |

## Layout

```
src/mini_golf/        the code (a Python package; nothing runs on import)
  perception/         ball_detector.py (find the ball in a camera frame),
                      ball_search.py (sweep the head / turn the base until it's found)
  navigation/         goal.py (Nav2 goals), final_approach.py, base.py (small direct base moves)
  manipulation/       arm.py (moves that avoid the basket), startup.py, swing.py
  game/               course.py (hole position), shot.py (where to stand), play.py (the full shot)
  devtools/           planning.py (path planning without the robot)
  paths.py, ros_utils.py, robot_specs.py   shared helpers
scripts/              everything you run by hand (thin wrappers around src/)
launch/               ROS launch files
config/               nav2_params.yaml, course.yaml, rviz/
assets/maps/          WVH map, keepout zones, simulator map
tests/                pytest unit tests
docs/                 navigation.md, path_planning.md, robot_testing.md
output/               debug images and planning pictures (not in git)
archive/              early prototypes, kept for reference
```

The scripts find `src/` on their own, so nothing needs to be installed and the
repo can live anywhere. The commands above assume `~/mini_golf`.

## More

- [docs/navigation.md](docs/navigation.md): how driving to a pose works, the Nav2 setup, tuning
- [docs/path_planning.md](docs/path_planning.md): testing path planning without a robot
- [docs/robot_testing.md](docs/robot_testing.md): step-by-step checks on the robot
