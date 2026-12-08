# mini_golf

A Stretch 3 robot that plays mini golf. It homes itself and gets its club ready,
looks around with its head camera until it finds the white golf ball, drives to
the spot beside the ball facing the target, and swings the club with its wrist.
The target is an object the ball has to touch: a white bowling pin, for now.

Today it plays one shot. [PLAN.md](PLAN.md) is the plan (and status) for playing
a whole game on its own.

This page is how to run it. Commands assume the repo is at `~/mini_golf` on the
robot's computer.

---

## 1. Before you start

**Every terminal** needs this first:

```bash
source ~/ament_ws/install/setup.bash
```

**Every session** (after power-on, or if another program was using the robot):

```bash
stretch_free_robot_process.py     # free the hardware from any other process
stretch_robot_home.py             # home the joints (needed after every power-on)
stretch_robot_stow.py             # stow the arm
```

**On the robot:** the club is in the gripper, the run-stop button is within reach,
and the area around the robot is clear (it doesn't see anything lower than its
lidar, 17 cm up, except the ball).

---

## 2. Pick a mode

Set in `config/course.yaml`:

| | Test mode (`use_map: false`, the default) | Real course (`use_map: true`) |
|---|---|---|
| When | Any room, when the robot isn't in the mapped WVH area | On the WVH map |
| Where the target is | `target_from_start: [ahead, left]`: metres from where the robot is when `play.py` starts (negative left = right) | `target: [x, y]` on the map, set by clicking it in RViz (step 3b) |
| How it drives | Wheel odometry, straight lines, around the ball | Nav2 path planning on the map |
| Localization | Not needed | Must set the pose in RViz and pass the check |

Test mode: place the robot, place the target, measure from the robot to the target with
a tape measure, and put that in `target_from_start`. For example `[3.0, 0.5]` is 3 m
straight ahead and 0.5 m to the left.

---

## 3. Run a shot

Use three terminals (T1, T2, T3), each sourced as above.

### T1: navigation (leave it running)

```bash
ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py
```

This starts the driver, the lidar, localization, Nav2 and RViz. **Don't also start
`stretch_driver.launch.py`.** Wait for `Managed nodes are active` to appear twice
(about 10–20 s).

In the test room with `test_room_driver: nav2` (`config/course.yaml`), add
`use_map:=false`: no map or localization, and Nav2 plans in the odom frame
([docs/navigation.md](docs/navigation.md#nav2-in-the-test-room-use_mapfalse)).

If you're over SSH without the robot's screen, add `use_rviz:=false` (or
`export DISPLAY=:1` first): if RViz can't open a window, the whole launch shuts down.

### T2: head camera (leave it running)

```bash
ros2 launch stretch_core d435i_low_resolution.launch.py
```

Check both are working (in T3):

```bash
ros2 topic hz /scan_filtered            # lidar: about 7–10 Hz
ros2 topic hz /camera/color/image_raw   # camera: about 15 Hz
```

Ctrl-C each after a few lines. If either shows nothing, see **Troubleshooting**.

### 3b. Real course only: localize and set the target

Skip this in test mode.

1. In RViz click **2D Pose Estimate**, click where the robot really is on the map
   and drag the way it faces. The red laser points should land on the map's walls.
2. Check it (T3), and repeat step 1 until it says `LOCALIZED`:
   ```bash
   python3 ~/mini_golf/scripts/check_localization.py
   ```
3. Set the target: run this, then click the target in RViz with **Publish Point**:
   ```bash
   python3 ~/mini_golf/scripts/set_target.py --once
   ```

### T3: play

```bash
python3 ~/mini_golf/scripts/give_club.py     # put the club in the gripper (it tucks)
python3 ~/mini_golf/scripts/play.py          # play the hole
```

`play.py` plays strokes until the ball touches the pin (G5). Each stroke:

1. **Find the pin and the ball**: the pin with the camera and the lidar; the ball
   in view (first stroke) or where the last stroke's track says it went (it drives
   to a viewing spot or sweeps the head if it has to).
2. **Choose the shot** (`game/shot_planner.py`): the direction and wrist speed
   with the best chance of touching the pin, or a lay-up closer to it, with room
   for the robot and the swing.
3. **Drive and line up**: drives with the club tucked to 0.5 m behind where it
   will stand, measures the ball again, then lines up precisely with small moves.
4. **Check and swing**: a lidar check of the swing's arc, then the swing.
5. **Follow the ball and judge**: the head follows the ball; HIT, MISS or (if it
   can't tell) UNSURE, when it asks you (y/n).

Between strokes it asks for help (in the terminal) when the ball is stuck
against something, can't be found, or two strokes in a row fail. Type `s` at a
prompt to stop. The last line is `Game over: HIT after N stroke(s)` (or `STOPPED
... (why)`). Options: `--target X Y` (the pin, instead of `config/course.yaml`),
`--ball X Y` (a rough first ball position), `--one-stroke`, `--max-strokes N`,
`--no-ask` (stop instead of asking), `--startup` (home, stow and take the club
first, instead of `give_club.py`). Everything is logged in
`output/games/<time>_game/`.

Tape or other small white things on the floor can look like the ball. If
several are in view at the start, it lists them and asks which is the ball
(type its number). From then on it ignores the others for the rest of the game.

The terminal only shows what matters while playing (the steps, the prompts,
warnings). The routine lines (every head and arm move, every blob the camera
looks at) are in the run's `log.txt` and in `output/logs/<time>_<script>.log`,
which every script writes.

The robot never drives with the club out: every drive and base turn first checks
the arm is tucked (club high and inside) or stowed, and tucks it if not.

To stop at any time: **press the run-stop**, or Ctrl-C in T3.

---

## 4. Testing one part at a time

All of these need T1 running. The ones that look for the ball also need T2.

| Command | What it does |
|---|---|
| `python3 ~/mini_golf/scripts/run_startup.py` | Only the startup routine (home, stow, claw, arm up, club inside) |
| `python3 ~/mini_golf/scripts/run_detection.py [--frame base_link] [--n 20] [--pin X Y]` | Tilt the head down, save what the camera sees to `output/debug/`, print the ball position n times (default 5, map frame) with the median and spread; `--pin` ignores the white pin's pixels |
| `python3 ~/mini_golf/scripts/run_target_detection.py --at X Y [--move-test]` | Find the white pin near (X, Y) (`base_link` by default) with the camera and the lidar; `--move-test` measures how small a push on it is noticed |
| `python3 ~/mini_golf/scripts/run_track.py [--pin X Y]` / `--swing [--speed S]` | Follow the rolling ball with the head (roll it by hand, or hit it with `--swing`) and report where it stopped; saves the track to `output/track/` |
| `python3 ~/mini_golf/scripts/run_look_at.py X Y [Z] [--frame F]` / `--follow` | Point the head camera at a point (default `base_link`), save a picture with the centre marked; or keep the head on the ball |
| `python3 ~/mini_golf/scripts/run_scan.py` | Look around (and turn the base) until the ball is found |
| `python3 ~/mini_golf/scripts/run_line_up.py` | Find the ball and line up beside it; **no swing**. Add `--ball X Y` to skip finding it |
| `python3 ~/mini_golf/scripts/run_swing.py [--speed S] [--stop-before-downswing]` | Only the swing, with the robot already next to the ball. `--speed` sets the downswing's wrist speed (rad/s, how hard it hits) and the measured speed is logged. `--stop-before-downswing` lowers the club, waits for Enter, then tucks without hitting |
| `python3 ~/mini_golf/scripts/calibrate_swing.py [--speeds 1 1.5 2 2.5] [--repeats 3]` | Hit the ball at several speeds (you place it each time) and track where it stops; fits distance against speed and the direction scatter, writes `config/swing_calibration.yaml`. `--fit-only CSV` refits saved shots |
| `python3 ~/mini_golf/scripts/measure_club.py` | Measure where the club head is at impact for several arm extensions (you place the ball against the club face each time); writes `config/club.yaml` |
| `python3 ~/mini_golf/scripts/run_obstacle_map.py [--seconds 10] [--no-turn]` | Build the obstacle map from the lidar (and the map on the real course), turning once; saves a picture to `output/obstacles/grid.png` |
| `python3 ~/mini_golf/scripts/run_help.py [--choices y n]` | Test asking for help: stop, tuck the club, log `HELP NEEDED` and wait for a key press |
| `python3 ~/mini_golf/scripts/give_club.py` | Give the robot the club: arm up to the tuck height, gripper outward, claw open 3 s (`--open-time` to change), close, tuck |
| `python3 ~/mini_golf/scripts/run_tuck.py` | Tuck the club (high and inside, the pose to drive in) from any arm pose |
| `python3 ~/mini_golf/scripts/check_localization.py` | Real course: does the lidar scan line up with the map? |
| `python3 ~/mini_golf/scripts/set_target.py [--once]` | Real course: save each RViz "Publish Point" click as the target (`set_hole.py` is the old name and still works) |
| `python3 ~/mini_golf/scripts/go_to_goal.py X Y YAW` | Real course: drive to a map pose with Nav2 (m, m, rad) |

`run_detection.py` and `run_scan.py` print positions in the map frame. In test
mode those numbers are only meaningful relative to each other.

Without the robot:

| Command | What it does |
|---|---|
| `cd ~/mini_golf && python3 -m pytest -q -p no:anyio` | Unit tests, after sourcing ROS (`-p no:anyio` is needed on the robot: a user-installed `anyio` package breaks the system pytest; it's harmless elsewhere) |
| `python3 ~/mini_golf/scripts/sim_run.py [--scenario S] SCRIPT [ARGS]` | Run a robot script against a simulated robot and room (camera, lidar, arm, ball); see [docs/simulator.md](docs/simulator.md) |
| `ros2 launch ~/mini_golf/launch/plan_only.launch.py [use_rviz:=true]` | Nav2 planner only, on the WVH map |
| `python3 ~/mini_golf/scripts/plan_path.py SX SY SYAW GX GY GYAW [--obstacle X Y R]` | Plan one path (optionally around fake obstacles) and save a picture to `output/planning/`; `--interactive` to click start, goal and obstacles in RViz |
| `python3 ~/mini_golf/scripts/run_approach.py [--ball X Y] [--target X Y] [--check] [--show]` | Drive to the staging pose and line up precisely for a straight shot (no swing): logs every correction and the final errors; `--check` runs the pre-swing check, `--show` lowers the club to 6 cm behind the ball to measure |
| `python3 ~/mini_golf/scripts/run_search.py --hint X Y [--last X Y] [--driver nav2] [--no-ask]` | Find the ball starting from where it should be: look there and round it, drive to a viewing spot if it's out of view, then sweep, then ask for help |
| `python3 ~/mini_golf/scripts/run_hit_check.py --pin X Y [--rolls 5] [--no-ask]` | Roll the ball at the pin by hand; the robot tracks it and judges HIT / MISS / UNSURE (asks you if unsure), then you say what really happened and it keeps score |
| `python3 ~/mini_golf/scripts/play.py [--target X Y] [--ball X Y] [--one-stroke] [--max-strokes N] [--no-ask] [--startup]` | The whole hole (G5): strokes until the ball touches the pin, asking for help when stuck or lost; logs everything in `output/games/<time>_game/` |
| `python3 ~/mini_golf/scripts/run_stroke.py --target X Y [--ball X Y \| --hint X Y] [--dry-run] [--no-ask]` | One stroke end to end (G4): find the ball and pin, choose the shot, drive, line up, check, swing, track, judge the hit; logs everything in `output/games/<time>_stroke/` |
| `python3 ~/mini_golf/scripts/plan_shot.py --ball X Y --target X Y [--box X0 Y0 X1 Y1] [--grid DIR]` | Choose a shot offline (G3): the best directions and speeds, the chance of a hit, where misses end, where the robot would stand; saves a picture. No robot needed |
| `python3 ~/mini_golf/scripts/analyze_tracks.py [DIR ...] [--skip S] [--plot PNG]` | How jumpy the logged ball tracks are (along / across the line of sight, moving / still, by head speed) and the `tracker.HEAD_MOTION_SIGMA` they suggest; no robot needed |
| `python3 ~/mini_golf/scripts/show_game.py [DIR]` | Summarise and draw a run's log from `output/games/` (default: the newest); `run_track.py` and `calibrate_swing.py` write these |
| `python3 ~/mini_golf/scripts/run_planning_cases.py` | A set of planning cases with PASS/FAIL checks |

---

## 5. Settings you might change

| What | Where |
|---|---|
| Test or real mode, target position | `config/course.yaml` |
| Target size and colour (bowling pin) | `target_shape` in `config/course.yaml` |
| Club length (24 in), club height (16 in), gripper tip height at the swing (43 cm) and when tucking (at least 80 cm) | `CLUB_REACH`, `CLUB_DROP`, `SWING_TIP_HEIGHT`, `TUCK_MIN_TIP_HEIGHT` in `src/mini_golf/robot_specs.py` |
| Measured club head position at impact (overrides the club length above) | `config/club.yaml`, written by `measure_club.py` |
| How far the ball rolls for each swing speed, and how straight | `config/swing_calibration.yaml`, written by `calibrate_swing.py` |
| Swing angles, arm extension, downswing speed and its limits | top of `src/mini_golf/manipulation/swing.py` |
| Tucked pose, basket limits | top of `src/mini_golf/manipulation/arm.py` |
| Claw open time and angles, startup arm moves | top of `src/mini_golf/manipulation/startup.py` |
| Ball colour threshold (white) | `WHITE_LOWER` / `WHITE_UPPER` in `src/mini_golf/perception/ball_detector.py` |
| Test-mode driving speed, how far to keep from the ball | top of `src/mini_golf/navigation/odom_drive.py` |
| Nav2 speed and tolerances | `config/nav2_params.yaml` |

---

## 6. Troubleshooting

| What you see | What to do |
|---|---|
| Camera: `xioctl(UVCIOC_CTRL_QUERY) failed ... Connection timed out`, or `device ... d435 is NOT found` | The head camera dropped off USB. `lsusb \| grep 435` should list it. If not: power the robot fully off and on; if it keeps happening, reseat the head camera cable. |
| `play.py`: `timed out waiting for camera frames`, then the scan finds nothing | Same as above: T2 isn't getting frames. |
| T1 starts, but stays stuck at "Activating planner_server" and logs `"map" ... does not exist` | No lidar scans: `ros2 topic hz /scan` shows nothing. Check that the lidar on the base is spinning; power-cycle the robot if not. |
| T1 shuts everything down right after starting, with `rviz2 ... process has died` | RViz couldn't open a window: use `use_rviz:=false`, or `export DISPLAY=:1`. |
| Real course: robot drives confidently to the wrong place, or past the ball | Not localized. Set **2D Pose Estimate** again and rerun `check_localization.py`. |
| Nav2: `collision ahead` / `failed to make progress`, robot wanders | Restart T1 after any change to `config/nav2_params.yaml`. |
| Lines up on something that isn't the ball | Look at `output/debug/debug_color.png`. Other white things on the floor can be mistaken for the ball; move them away. |
| `Clamped {'joint_lift': 0.49} -> {'joint_lift': 0.86} to avoid the basket` during startup | Normal: the arm stays above the basket until it's out for the swing. |

---

## 7. Where things are

```
scripts/              everything you run by hand
src/mini_golf/        the code
  perception/         finding the ball (ball_detector.py, ball_search.py), the pin
                      (target_detector.py), pointing the head (head.py), tracking
                      the rolling ball (tracker.py)
  navigation/         driving: Nav2 goals (goal.py, final_approach.py), never with the club
                      out (drive_guard.py), test-mode driving
                      (odom_drive.py), small direct base moves (base.py), telling Nav2
                      where the ball is (ball_obstacle.py), localization check (localization.py)
  manipulation/       startup.py, swing.py, arm.py (keeps the arm off the basket; tuck),
                      club.py (club head position against arm extension)
  game/               course.py (mode, target), shot.py (where to stand), play.py (the game loop, G5),
                      stroke.py (one stroke, G4), shot_planner.py (choosing the shot, G3),
                      help.py (asking a person: log a message, wait for a key press),
                      shot_model.py (swing speed -> roll distance and direction),
                      record.py (the game log), ball_model.py (where a hit ball rolls
                      and bounces)
  devtools/           planning.py (path planning without the robot), sim/ (simulated robot)
  world/              obstacles.py (the obstacle map: map walls + what the lidar has seen)
  robot_specs.py      measurements of the robot and the club
  paths.py, ros_utils.py   where files are; small ROS helpers
launch/               ROS launch files
config/               course.yaml, nav2_params.yaml, rviz/, club.yaml and
                      swing_calibration.yaml (once measured)
assets/maps/          WVH map, keepout zones, simulator map
tests/                unit tests
docs/                 navigation.md, path_planning.md, robot_testing.md, simulator.md
output/               debug images, planning pictures, tracks, calibration data, game logs
                      (games/; not in git)
archive/              early prototypes, kept for reference (not maintained)
```

The scripts find `src/` on their own, so nothing needs to be installed and the
repo can live anywhere.

More detail:
- [docs/navigation.md](docs/navigation.md): how driving works (Nav2, test mode), the Nav2 setup, tuning
- [docs/path_planning.md](docs/path_planning.md): testing path planning without a robot
- [docs/simulator.md](docs/simulator.md): running the robot scripts against a simulated robot
- [docs/robot_testing.md](docs/robot_testing.md): step-by-step checks on the robot
- [PLAN.md](PLAN.md): the plan for a full autonomous game, and what's done so far
- [R5_Testing.md](R5_Testing.md): the next robot session (R5, one hour): full games in the test room, and the sheet to fill in
- [R4_Testing.md](R4_Testing.md): the fourth robot session's guide (kept as a record; its results are in `PLAN.md` section 8)
- [R3_Testing.md](R3_Testing.md): the third robot session's guide (kept as a record; its results are in `PLAN.md` section 8)
- [R2_Testing.md](R2_Testing.md): the second robot session's guide (kept as a record; its results are in `PLAN.md` section 8)
- [R1_Testing.md](R1_Testing.md): the first robot session's guide (kept as a record; its results are in `PLAN.md` section 8)
