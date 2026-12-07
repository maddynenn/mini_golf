# Testing on the robot

Step-by-step checks, from the software install up to a full shot. All commands
run on the robot's computer. T1 / T2 / T3 = terminal 1 / 2 / 3, and every
terminal needs `source ~/ament_ws/install/setup.bash` first.

Parts A and B check navigation on the WVH map. Part C checks each game part and
then the full shot, on the real course or in test mode (`use_map` in
`config/course.yaml`, see the README).

---

## A. Setup and checks

### 1. Software (once)

```bash
# All three must be listed
ros2 pkg list | grep -E 'nav2_regulated_pure_pursuit_controller|nav2_bringup|spatio_temporal_voxel_layer'

# Note the stretch_ros2 version (this code was written against the humble branch, May 2026)
git -C ~/ament_ws/src/stretch_ros2 log -1 --oneline

# Unit tests: expect no failures
cd ~/mini_golf && python3 -m pytest -q -p no:anyio
```

If a package is missing, stop here: Nav2 won't start without it.

### 2. Prepare the robot (every session, T1)

```bash
stretch_free_robot_process.py     # free the hardware from any other process using it
stretch_robot_home.py             # home the joints (needed after every power-on)
stretch_robot_stow.py             # stow the arm before driving
```

Put the robot somewhere in open space in WVH that you can find on the map.

### 3. Launch navigation (T1, leave it running)

```bash
ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py
```

Wait until the log shows `Managed nodes are active` twice (localization and
navigation), about 10–20 s. Messages about waiting for transforms before that are
normal. This also starts the driver and the lidar: don't start
`stretch_driver.launch.py` separately.

RViz opens on the robot's screen. If you're working over SSH without a screen,
launch with `use_rviz:=false` and run RViz on a laptop on the same network with the
same `ROS_DOMAIN_ID`:

```bash
# On the laptop
source /opt/ros/humble/setup.bash
ros2 launch nav2_bringup rviz_launch.py
```

### 4. Start the head camera (T2, leave it running)

```bash
ros2 launch stretch_core d435i_low_resolution.launch.py
```

Needed to find the ball. Nav2's depth-camera obstacle layer is off by default
(the camera sees the club as an obstacle), so Nav2 only uses the lidar; see
[navigation.md](navigation.md).

### 5. Check the wiring (T3)

```bash
ros2 topic echo /mode --once                 # expect: data: navigation
ros2 topic hz /scan_filtered                 # expect ~10 Hz; Ctrl-C to stop
ros2 topic info -v /stretch/cmd_vel          # expect subscriber stretch_driver,
                                             # publishers controller_server and behavior_server
ros2 topic hz /camera/depth/color/points     # expect messages; Ctrl-C to stop
```

If `/mode` isn't `navigation`, run `ros2 service call /switch_to_navigation_mode std_srvs/srv/Trigger`.

### 6. Localize

1. In RViz click **2D Pose Estimate**, then click where the robot really is on the
   map and drag in the direction it faces.
2. Check the red laser points line up with the map's walls. If not, set the pose again.
3. Read back the pose AMCL now has (T3):

   ```bash
   ros2 run tf2_ros tf2_echo map base_link     # Ctrl-C after a few lines
   ```

   `Translation` is x, y; the last number of `RPY (radian)` is the yaw. Write these
   down: the start pose is a handy known-good goal to return to.
4. Check it: repeat step 1 until this prints `LOCALIZED` (exit code 0):

   ```bash
   python3 ~/mini_golf/scripts/check_localization.py
   ```

---

## B. Navigation

### 1. Choose test goals

Pick goals 1–2 m away in open floor. To read a point's coordinates, click
**Publish Point** in RViz, click the spot, and read it from:

```bash
ros2 topic echo /clicked_point --once
```

Choose the yaw yourself (radians, 0 = map +x, 1.57 = +y, 3.14 = -x, -1.57 = -y).
Mark the goal spot on the floor with tape (a cross under the robot's centre and a
line for the heading) so you can measure the real error later.

### 2. Nav2 on its own

In RViz click **Nav2 Goal** and click/drag a goal ~1 m away. Check:

- the green planned path appears, and the robot turns to face it, then drives
  along it smoothly without stopping and starting;
- it stops within ~15 cm of the goal (Nav2's tolerance).

The same from the command line (QZ = sin(YAW/2), QW = cos(YAW/2); Ctrl-C to cancel):

```bash
ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: X, y: Y}, orientation: {z: QZ, w: QW}}}}"
```

If it plans but doesn't move, go back to A.5 (`/mode` and `/stretch/cmd_vel`).
Pressing the runstop at any time stops it.

### 3. go_to_goal (T3)

```bash
python3 ~/mini_golf/scripts/go_to_goal.py X Y YAW
```

For example, after a Nav2-only move, send the start pose from A.6 to come back.
With the final approach switched off (the current setting, see
[navigation.md](navigation.md)), watch for:

```
Nav2: going to (X, Y, YAW)
Nav2 done (final approach disabled): 8.2 cm, 4.1 deg from goal
Reached goal
```

With it switched on, the middle line is instead one `Final approach N: ... cm, ... deg
from goal` line per attempt.

`echo $?` afterwards prints `0` on success, `1` on failure. Ctrl-C cancels the goal
and stops the base. If it misbehaves, see the tuning tables in
[navigation.md](navigation.md#tuning).

### 4. Measure accuracy

Send the taped goal 3–5 times, from different start positions (use Nav2 Goal in RViz
to move away in between). Each time record:

- the `Nav2 done` (or last `Final approach N:`) line: the error relative to AMCL;
- the tape-measured error from the floor mark (error relative to the real floor;
  expect this to be bigger, AMCL is typically good to ~5–10 cm);
- the time taken (and, with the final approach on, how many attempts it needed).

### 5. Obstacles not on the map

1. Put a box in the middle of a path the robot will take, then send a goal past it.
   Nav2 should plan around it (RViz shows the box in the costmap). Use a box taller
   than the lidar (17 cm): with the depth camera layer off, lower things aren't seen.
2. Only with the final approach on: put a box ~25 cm in front of where the robot
   will stop, with the goal set so the final approach drives towards it. It should
   log `Obstacle in the way, waiting`, continue if you remove the box within 10 s,
   and otherwise fail with `Still blocked, giving up`.

### 6. Speed up (only once B.2–B.5 work)

Edit `desired_linear_vel` in `~/mini_golf/config/nav2_params.yaml`
(0.2 now; the starter used up to 0.3 m/s), then restart the launch (Ctrl-C in
T1 and run A.3 again, then set the pose again).

---

## C. Game parts and the full shot

Keep T1 (navigation) and T2 (camera) running. Give the arm room: it moves out to
the robot's right side.

- **Real course** (`use_map: true`): localize first (A.6). Before C.4, set the
  target: run `python3 ~/mini_golf/scripts/set_target.py --once` (T3) and click the
  target with **Publish Point** in RViz; it is saved to `config/course.yaml`.
- **Test mode** (`use_map: false`): no localizing. Put the robot where it will
  start, measure from it to the target, and set `target_from_start: [ahead, left]` in
  `config/course.yaml`. Positions in C.4 are then in the odom frame, and
  `run_detection.py` / `run_scan.py` still print map-frame numbers (only useful
  relative to each other).

### 1. Startup (T3)

```bash
python3 ~/mini_golf/scripts/run_startup.py
```

The robot homes (~30 s) and stows. It then lifts and extends the arm, turns the
gripper outward, opens the claw for 2 s and closes it, raises the arm to the top,
and turns the gripper to the front and then inward. The last log line is
`Startup: done`. A `Clamped {'joint_lift': 0.49} -> {'joint_lift': 0.86}`
warning near the start is normal: the arm stays above the basket until it's out
for the swing. Check the arm never touches the basket on the base.

### 2. Detection

Put the ball on the floor about 1.2 m in front of the robot.

```bash
python3 ~/mini_golf/scripts/run_detection.py
```

Expect `detection: depth from /camera/aligned_depth_to_color/image_raw`, then five
`[i] find_ball -> (x, y)` lines that agree to within a few cm, and a `Median
(...), spread ... cm` line. Compare them with **Publish Point** on the ball. Look
at `output/debug/debug_color.png` (what the camera saw) and
`output/debug/debug_mask.png`: the ball should be a white blob. If it isn't found,
see the thresholds at the top of `src/mini_golf/perception/ball_detector.py`.

`output/debug/debug_body.png` is the picture with the **robot-body mask** tinted
red: the detector ignores white pixels there (the arm, wrist, gripper, ArUco
markers and club; `perception/robot_body.py`). With the club lowered (e.g. after
`run_swing.py --stop-before-downswing`, or during `measure_club.py`), check that
the red covers the arm, wrist, gripper and club, and not the floor around the
ball. If it misses part of the robot, raise that part's radius in
`robot_body.PARTS`; if it covers too much floor, lower it.

To check accuracy relative to the robot (no localization needed), report in
`base_link` (x forward, y left, from the middle of the base) and compare with a
tape measure, with the ball at about 0.5, 1, 2 and 3 m:

```bash
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20
```

Good: a spread of about 1 cm at 1 m and 3 cm at 3 m. Then stand the pin on the
floor 1 m ahead, put the ball touching it, and give the pin's position
(`base_link`, at the middle of its base) so its white pixels are ignored:

```bash
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20 --pin 1.0 0.0
```

The ball should still be found on most frames (without `--pin` it usually isn't:
the ball and pin merge into one white blob). Further away it gets harder: at
2 m the ball is only ~7 px across.

### 2a. Pointing the head

Put the ball on the floor and give its position in `base_link` (x forward, y
left, from the middle of the base; measure with a tape):

```bash
python3 ~/mini_golf/scripts/run_look_at.py 1.0 -0.5
```

The head turns to the point and logs `Head: pan ..., tilt ...`. It then saves
`output/look_at/look_at.png` (upright, with a red cross at the centre) and logs
`Ball at (...) in base_link, N deg from the image centre`; under ~3° is good.
Try a point ahead, one on the right 20 cm in front of where the club hits (`0.2 -0.75`;
the robot hides the impact spot itself from the camera) and one
behind on the right (`-1.0 -0.5`). Then roll the ball slowly by hand while the
head follows it:

```bash
python3 ~/mini_golf/scripts/run_look_at.py --follow --seconds 30
```

### 2b. Finding the pin

Stand the pin on the floor and measure where it is in `base_link` (x forward, y
left, from the middle of the base, to the middle of the pin's base):

```bash
python3 ~/mini_golf/scripts/run_target_detection.py --at 2.0 0.0
```

The head looks at the pin, then ten lines like `[i] camera (x, y)  lidar (x, y)
-> (x, y) from camera+lidar` follow (`-` = that sensor didn't see it), and
`output/target/target.png` is saved. Try 1, 2 and 3 m away. Readings should agree
within ~2 cm; `from config` means neither sensor saw it. A pin within ~20 cm of a
wall or other white thing is only found by the lidar.

To see how small a knock is noticed (hit detection uses this):

```bash
python3 ~/mini_golf/scripts/run_target_detection.py --at 2.0 0.0 --move-test
```

and push the pin 1, 2, 3 cm, pressing Enter after each; each move is logged.

### 2c. Tracking a rolling ball

With the ball on the floor in view of the robot (it searches if it isn't):

```bash
python3 ~/mini_golf/scripts/run_track.py
```

When the log says `Tracking: roll the ball now`, roll it away from the robot by
hand (slow, then medium, then fast; one roll per run). The head follows it. The
run ends with `STOPPED: ...` (seen still for a second) or `LOST: ...` (out of
sight long enough to have stopped, for example behind a box), the fastest speed
seen, and where it stopped or should have. Measure where it really stopped and
compare. Tracks are saved to `output/track/track_<time>.csv`. Add `--pin X Y`
(odom frame) if the pin is in view.

Once the robot can line up (C.4), `run_track.py --swing [--speed S]` hits the ball
and tracks the shot. The club stays down until the ball stops, because the head
can't move while the arm does.

### 2d. Did the ball hit the pin?

Stand the pin about 2 m in front of the robot and give its position (odom: x
forward, y left of where the robot started):

```bash
python3 ~/mini_golf/scripts/run_hit_check.py --pin 2.0 0.0 [--rolls 5] [--no-ask]
```

It finds the pin (camera and lidar), then for each roll asks you to put the ball
about 1 m short of the pin, in view, and press Enter. When the log says
`Tracking: roll the ball now`, roll it at the pin, just past it (about 5 cm from
its edge) or well past it. It follows the ball, looks for it if it went out of
sight, and logs `hit check: HIT` / `MISS` / `UNSURE` with the reason (on UNSURE it
asks you unless `--no-ask`). Then type what really happened (`y` it touched, `n`
it didn't). The last line is the score: `Hit check: N right, M wrong (K false
hits), U unsure`. A false hit is the worse mistake (it ends a game early). The
rules are at the top of `src/mini_golf/game/hit.py`.

### 3. Searching for the ball

Put the ball somewhere around the robot (not straight ahead).

```bash
python3 ~/mini_golf/scripts/run_scan.py
```

The head sweeps from the left, across the front and round the right side to the
back, at three tilts. It stops
at `scan: ball at (x, y) in map`, then logs `Ball found at ...`. If the ball isn't
seen anywhere, the base turns 90° and the head sweeps again, up to three times (a
full circle).

### 3a. Searching from a hint (P6)

```bash
python3 ~/mini_golf/scripts/run_search.py --hint X Y [--last X Y] [--driver nav2] [--no-ask]
```

`--hint` is where the ball should be (as the tracker's predicted rest would be);
`--last` where it was last seen. It looks at the hint and round it (only what it can
see from here: within 3.5 m and not behind anything the lidar has seen), then, if
none of that was in view, drives to a viewing spot (`search: out of view from here;
driving to (...)`) and looks again, then sweeps, then asks you to put the ball in
view. It ends with `Found the ball at (...) (how: hint / viewpoint / sweep / help)`.
Try: the ball near the hint (`how: hint`), the ball well away from the hint (`how:
sweep`), and the ball behind a box taller than the camera can see over with the hint
there (`how: viewpoint`). With odometry driving it only picks spots it can drive to
in a straight line; with `--driver nav2` (and the launch's `use_map:=false` in the
test room) it can go round things.

### 4. Lining up

First with a ball position you give (map frame, read with **Publish Point** on the
ball; in test mode an odom position):

```bash
python3 ~/mini_golf/scripts/run_line_up.py --ball X Y
```

Then with detection (the robot stows and searches first):

```bash
python3 ~/mini_golf/scripts/run_line_up.py
```

Expect `Lined up: robot at (...), 0.75 m from the ball, facing 28 deg right of the
ball-to-target line for the swing's bias; the shot would be N deg off the target`.
The swing sends the ball ~28 deg left of where the robot faces (measured in R1),
so the robot faces that much right of the line from the ball to the target, with
the ball ~0.75 m off its right side, where the club head passes. N is what's left
after Nav2's tolerance (up to ~14 deg); the precise approach below fixes it.
Check on the floor that it didn't touch the ball on the way.

### 4a. The precise approach (N2, N4, N5)

```bash
python3 ~/mini_golf/scripts/run_approach.py [--ball X Y] [--target X Y] [--check] [--show]
```

(After R3: the arm stays tucked during the small moves (the extension is only
chosen, and the swing or `--show` sets it), and the ball is re-measured from the
staging pose, `Ball re-measured from staging: ...`, before lining up.)
It first finds the pin near the target and ignores its white pixels from then on
(`Pin at (...)`; `--no-pin` if there's none). It checks the ball with the camera
before moving: with `--ball X Y` it takes the ball it sees nearest that spot, within
40 cm (`Ball checked: at (...), N cm from --ball`), and stops if there's none; without
`--ball` it stops if more than one ball-like thing is in view (`Not driving: 2
ball-like things in view: (...), (...)`): take the others away, or say which with
`--ball`. During the small moves it only accepts a ball close to where it should be,
refuses a move that would bring the base near the ball, and keeps the moves within
0.8 m of where they started. It then checks the stance on the lidar's obstacle map
(`Stance: ok`, or `Stance: no room for the base at ...` / `an obstacle in the swing
arc ...` and it stops: `--no-stance-check` skips it), drives to the **staging pose** 0.5 m back
from the shot pose with the club tucked (Nav2 with the ball marked as an obstacle,
or odometry round it: `test_room_driver` in `config/course.yaml`, or `--driver`),
then lines up in small steps: `approach N: ball (...) in base_link, heading ... off,
extension ...: rotate / extend / translate / sidestep ...` until the ball is 20 cm in
front of the club head (within 1 cm) and the heading within 0.5 deg. The robot hides
the impact spot from the camera, so the last 20 cm forward are blind (odometry):
`approach: blind move 20.0 cm forward, odometry says ... cm`. Then `Lined up in N
looks: ...`.

- `--check`: the pre-swing check (`pre-swing check: ok`, or what's wrong). Put a box
  in the swing arc (in front of the club, within ~0.5 m): it must refuse.
- `--show`: lowers the club at the backswing side, then turns it slowly to 6 cm
  behind the ball. Measure: the club face level with the middle of the ball, ~6 cm
  behind it. Press Enter: it rises and tucks.
- Repeat from three approach angles (put the ball at different places around the
  robot). The R2 numbers: the final errors logged, and the tape measurements.

### 4b. One stroke (G4)

```bash
python3 ~/mini_golf/scripts/run_stroke.py --target X Y [--ball X Y | --hint X Y] [--dry-run] [--no-ask]
```

It finds the pin (camera and lidar) and the ball (the one ball-like thing in view,
or the nearest to `--ball`, or by searching from `--hint`), chooses the shot
(`shot 1..5: direction, speed, P(hit), where misses end`), drives to the best
shot's staging pose, lines up (`approach N: ...`, `Lined up in N looks: ...`),
runs the pre-swing check, swings at the chosen speed, follows the ball and
judges it: `Stroke 1: HIT / MISS / UNSURE / STUCK / NOT FOUND / FAILED (reason)`
and `Result: ...; the ball is now at (...)`. `--dry-run` stops after lining up.
Everything is logged in `output/games/<time>_stroke/` (as for `run_approach.py`,
plus the plan's picture and the track).

### 5. Swing

With the robot lined up from C.4 (clear the area around the arm):

```bash
python3 ~/mini_golf/scripts/run_swing.py
```

If the club isn't tucked it tucks first. Then the arm extends, the club turns to
the backswing side (towards the robot's back) while it is still high, the arm
lowers until the gripper tip is 43 cm above the floor, and the wrist swings through the
ball. Afterwards the club rises first and then tucks (high and inside). The
swing goes lower than startup's basket limit (lift 0.49 m, below the 0.86 m limit). The first time, run

```bash
python3 ~/mini_golf/scripts/run_swing.py --stop-before-downswing
```

which stops with the club lowered: check it clears the ball, the base, the basket
and the floor, then press Enter to tuck without hitting.

How hard it hits is the wrist speed in the downswing. Without `--speed` it uses
the driver's default; with it, the speed in rad/s (limited to
`MAX_DOWNSWING_SPEED` in `swing.py`), and optionally `--accel` in rad/s²:

```bash
python3 ~/mini_golf/scripts/run_swing.py --speed 2.0
```

Each run logs `downswing: asked ...; measured peak ... rad/s, at impact ... rad/s,
took ... s`, read from `/joint_states`. If the measured speed doesn't rise when
`--speed` does, stretch_body is limiting it.

To tuck the club from any pose (and see whether it counts as tucked):

```bash
python3 ~/mini_golf/scripts/run_tuck.py     # exit code 0 = tucked
```

### 5a. Measuring the club

Where the club head is at impact sets where the robot stands beside the ball.
Until it is measured it comes from hand measurements (`robot_specs.py`). With a
ball and room on the robot's right side:

```bash
python3 ~/mini_golf/scripts/measure_club.py
```

The club is lowered at the backswing side and turned slowly to the impact angle.
Then, for each of five arm extensions, the terminal asks you to place the ball
touching the middle of the club face on its front side and press Enter. Once, it
also asks you to slide the ball ~10 cm along the face. Each point is logged
against the hand measurements (`... cm off`). Afterwards the club is tucked and
`config/club.yaml` is written. Expect a fit slope of about -1. Commit the file.

### 5b. Calibrating the swing

How far the ball rolls for each swing speed, and how straight it goes, on this
floor. Needs a few metres of open floor in front of the robot, and ideally
`config/club.yaml` from 5a:

```bash
python3 ~/mini_golf/scripts/calibrate_swing.py --speeds 1 1.5 2 2.5 --repeats 3
```

For each shot the terminal asks you to place the ball 20 cm in front of where the
club head hits (the robot hides that spot from the camera), then tells you how to
move it (`move it 3 cm forward, 2 cm further out`) until it is within 2 cm; then
slide it straight back 20 cm and press Enter. Step back; the robot swings and follows the ball until it stops
(the club stays down until then). Each shot logs `... m, ... deg from straight
ahead`. Fetch the ball for the next one; type `s` at a prompt to stop early. At
the end the fit is logged: `distance = k * speed^p (up to ... m ...)` with the
deceleration and the direction ± scatter (R1 on carpet gave p ≈ 1), then
`Distance by speed (used instead of the power law): ...`, the median roll at
each speed, kept non-decreasing (R2's new club flattened above 2 rad/s, which a
power law can't follow); and `config/swing_calibration.yaml` is
written. Commit it, and re-run on each new floor surface. Saved shots can be
refitted later without the robot:

```bash
python3 ~/mini_golf/scripts/calibrate_swing.py --fit-only output/calibration/swings_<time>.csv
python3 ~/mini_golf/scripts/calibrate_swing.py --fit-only output/calibration/swings_<time>.csv --skip 8 12   # leave out bad shots
```

### 6. The whole hole

```bash
python3 ~/mini_golf/scripts/give_club.py
python3 ~/mini_golf/scripts/play.py [--target X Y] [--ball X Y] [--one-stroke] [--max-strokes N]
```

Strokes (`run_stroke.py`, above) until the ball touches the pin. On the real
course it first runs the localization check (and again before each stroke),
asking for the 2D Pose Estimate in RViz once if it fails, then stops with `Not
localized`. Between strokes it logs `Game: stroke N: RESULT, D m from the pin`;
it asks for help if the ball is stuck or lost or two strokes fail in a row
(type `s` to stop), and gives up after three failures. The last line is `Game
over: HIT after N stroke(s)` (or `STOPPED` / `MAX STROKES` and why). Logged in
`output/games/<time>_game/` (`game.json` with every stroke, `log.txt`,
`trace.csv`, pictures). `--startup` runs the startup routine first (it opens
the claw: only without the club in the gripper).

---

## Logs of each run

`run_track.py` and `calibrate_swing.py` log every run in `output/games/<date>_<time>_<kind>/`
(`game.json`, pictures). To see the latest one (no robot needed):

```bash
python3 ~/mini_golf/scripts/show_game.py
```

It prints each shot (where the ball started and stopped, the speed, the
result) and saves `game.png` in the folder. Copy `output/games/` off the robot
after a session: it isn't in git.

`run_approach.py`, `run_hit_check.py` and `run_search.py` also save, in their
folder: `log.txt` (every log line), `trace.csv` (the robot's pose and joints, 5
Hz, the whole run), and any error or Ctrl-C with its traceback in `game.json`.
`run_approach.py` adds pictures of what the camera saw at the start and at every
look (every ball-like thing marked), the obstacle map with the stance
(`01_stance.png`), and the pre-swing check's lidar scan. Copying `output/` off
the robot is enough to work out what happened, without the terminal.

How jumpy the tracks were, and whether it follows the head's motion (the head's
angles and speeds are logged with every tracked point):

```bash
python3 ~/mini_golf/scripts/analyze_tracks.py [output/games/<run> ...] [--skip "stroke 8"] [--plot out.png]
```

It prints the jumps along and across the camera's line of sight, moving against
still, by head speed, and either `suggest tracker.HEAD_MOTION_SIGMA = ...` or that
the jumps don't follow the head (then the cause is elsewhere).

## The obstacle map

With boxes taller than 17 cm placed around the robot, and the arm stowed or
tucked (it turns on the spot):

```bash
python3 ~/mini_golf/scripts/run_obstacle_map.py
```

After ~10 s it logs how many cells the lidar marked and saves
`output/obstacles/grid.png`: a 10 m square around the robot (x to the right, y
up), map walls black (real course only), lidar marks dark red, the robot as a
blue circle with a line for its heading. Each box should show (its near side) where it
really is. `--no-turn` skips the turn.

## Asking for help

When the game needs a person (a ball it can't find or can't play), it stops the
base, tucks the club, logs `HELP NEEDED: ...` and waits for a key press in the
terminal it was started from. Test that on its own:

```bash
python3 ~/mini_golf/scripts/run_help.py               # press Enter to continue
python3 ~/mini_golf/scripts/run_help.py --choices y n # type y or n, then Enter
```

The message is repeated every 30 s while it waits.

## Stopping

Ctrl-C in T1 and T2. If the navigation launch doesn't exit after ~10 s (Nav2's
lifecycle manager sometimes hangs), press Ctrl-C again. Check nothing is left
running with `ps aux | grep -E 'nav2|amcl|stretch_driver' | grep -v grep`.
