# R2: second robot session

**Ran on 2026-12-05.** Steps 3.1–3.6 passed; 3.7 (the approach) failed and has
been fixed offline; 3.7–3.10 move to R3. The results are in `PLAN.md` section 8
("R2 results"). This file is kept as the record of what R2 was.

How to test everything built since R1, first without the robot, then on it in
robot session R2. R2 also **re-measures everything that depends on the club**,
because the club has been replaced by a stiffer one since R1, and picks up the
numbers R1 didn't record. The checklist and the sheet for the numbers are at
the end (sections 4 and 5). `PLAN.md` has the full design and R1's results
(section 8); this file is the practical guide.

Contents:

1. What is waiting to be tested on the robot
2. Testing without the robot
3. Testing on the robot, behaviour by behaviour
4. The R2 checklist (what order to run things in)
5. The numbers R2 should fill in
6. After the session

---

## 1. What is waiting to be tested on the robot

**New since R1** ("Code ready" in `PLAN.md`: offline tests and the simulator
pass, nothing run on the robot yet):

| ID | Behaviour | Test script | Needs the robot for |
|---|---|---|---|
| P2 | The robot-body mask: the detector ignores the arm, wrist, gripper, ArUco markers and club (R1's false ball was a white marker on the wrist) | `run_detection.py` (saves `debug_body.png`) | That the mask covers the real arm and club, and nothing else |
| P4 | Tracking fixes: points timed by their image, detections trusted less while the head turns, the head logged with each point | `calibrate_swing.py`, then `analyze_tracks.py` | Whether the jumps follow the head's speed; tuning `HEAD_MOTION_SIGMA` |
| M4 | Distance = k·speed^p (was K·speed²); `--skip` for refits | `calibrate_swing.py` | The new club's curve and bias |
| N1 | Nav2 in the test room: launch with `use_map:=false` (no map or AMCL; map = odom) | `go_to_goal.py` | That Nav2 plans round a box in odom |
| G2 | Stance checks: room for the base at three poses, nothing in the swing arc | `run_approach.py` | Refusing a box near the ball before driving |
| N2 | The drive to the staging pose (0.5 m back), club tucked, round the ball | `run_approach.py` | Real driving round the ball |
| N4 | The precise approach: turn, set the extension (or sidestep), step, then 20 cm forward blind | `run_approach.py [--show]` | Real accuracy (tape), the blind move, short extensions |
| N5 | The pre-swing check: last look, blind-move odometry, lidar in the swing arc | `run_approach.py --check` | Refusing a box in the arc |
| P6 + N3 | Searching from a hint: look there, drive to a viewing spot if it's hidden, sweep, ask | `run_search.py --hint` | Finding the ball near, away from, and behind a box |
| P5 | Did the ball touch the pin? From the track and a look afterwards | `run_hit_check.py --pin` | Right answers on real rolls; no false hits |
| — | The shot pose turns about 28° right of the target for the swing's leftward bias | `run_approach.py`, `run_line_up.py` | Nothing on its own: through the approach |

**To re-test because of the new club** (it's stiffer; everything measured with
the old one may change):

| ID | What | Script |
|---|---|---|
| M2 | The tuck, the lowering, and the club's height above the carpet at the swing (the swing lift came from the old club's length) | `give_club.py`, `run_tuck.py`, `run_swing.py [--stop-before-downswing]` |
| M1 | Downswing speeds and slipping in the gripper | `run_swing.py --speed S` |
| M3 | Where the club head is for each extension (`config/club.yaml`) | `measure_club.py` |
| M4 | Speed to distance, the leftward bias and its scatter, the deceleration | `calibrate_swing.py` |
| G2 | The putter head's length (`feasibility.CLUB_TOE`, guessed 5 cm) | tape |

**R1 leftovers** (not recorded in R1): the downswing speeds and top speed, the
lowest wrist pitch, detection error, spread and range, the ball touching the
pin, the pin's reading spread, a white box near the pin, the tracker's
stop-point error.

Things to keep in mind:
- **The camera can't see the club's impact spot.** The robot's body hides it.
  Scripts that need the ball there (`measure_club.py`, `calibrate_swing.py`,
  the approach) place or line it up 20 cm in front and move it, or the robot,
  the last 20 cm.
- **One goal at a time.** The driver runs one motion goal at a time, so the head
  can't move while the arm does, and tracking starts after the downswing.
- **Calibration files are read when a script starts.** After
  `measure_club.py` or `calibrate_swing.py` writes a file, the next script run
  uses it. So the order in section 4 matters: club measurement, then
  calibration, then the approach (its stance uses both).

---

## 2. Testing without the robot

Do all of this on any computer with ROS Humble and the workspace (`~/ament_ws`),
**before** robot time, so the session only runs scripts.

```bash
source ~/ament_ws/install/setup.bash
cd ~/mini_golf
git checkout golf-planning && git pull
```

### 2.1 Unit tests (about 2.5 min)

```bash
python3 -m pytest -q -p no:anyio
```

All tests should pass (329 when this was written). Most of the time is the
simulator runs in `tests/test_sim.py`; `-k "not sim"` skips them (304 tests,
about 5 s).

### 2.2 Every R2 script in the simulator

`scripts/sim_run.py` runs a script, unchanged, against a simulated robot (arm,
head, camera with the arm and club in the picture, lidar, base, Nav2, ball, pin,
boxes); a simulated person answers the prompts. See `docs/simulator.md`. It
uses its own ROS domain and publishes nothing.

Each should end with `sim: exit code 0` (it took about 15 min for all of them
when this was written):

```bash
# the club (M1, M2, M3, M4)
python3 scripts/sim_run.py --speed 4 run_tuck.py
python3 scripts/sim_run.py --speed 4 --scenario club run_swing.py --speed 2.0
python3 scripts/sim_run.py --speed 4 --scenario club run_swing.py --stop-before-downswing
python3 scripts/sim_run.py --speed 5 --scenario empty measure_club.py --no-save
python3 scripts/sim_run.py --speed 5 --scenario empty calibrate_swing.py --speeds 1 2 2.5 --repeats 1 --no-save
# detection (P2)
python3 scripts/sim_run.py --speed 4 run_detection.py --frame base_link --n 5
python3 scripts/sim_run.py --speed 4 --scenario pin_touch run_detection.py --frame base_link --n 5 --pin 1.5 0.0
# Nav2 (N1, fake) and the approach (G2, N2, N4, N5)
python3 scripts/sim_run.py --speed 5 --scenario boxes go_to_goal.py 3.0 0.5 0.0
python3 scripts/sim_run.py --speed 5 --scenario approach run_approach.py --ball 1.5 -1.0 --target 3.5 0.0 --check
python3 scripts/sim_run.py --speed 5 --scenario approach run_approach.py --ball 1.5 -1.0 --target 3.5 0.0 --driver nav2 --show
python3 scripts/sim_run.py --speed 5 --scenario arc_box run_approach.py --ball 1.5 -1.0 --target 3.5 0.0
python3 scripts/sim_run.py --speed 5 --scenario arc_box run_approach.py --ball 1.5 -1.0 --target 3.5 0.0 --no-stance-check --swing 2.0
# search (P6, N3) and hit check (P5)
python3 scripts/sim_run.py --speed 5 --scenario search_open run_search.py --hint 2.0 -0.3 --no-ask
python3 scripts/sim_run.py --speed 5 --scenario search_open run_search.py --hint 2.0 1.2 --no-ask
python3 scripts/sim_run.py --speed 5 --scenario search_hidden run_search.py --hint 2.7 0.0 --driver nav2 --no-ask
python3 scripts/sim_run.py --speed 5 --scenario hit_check run_hit_check.py --pin 2.0 0.0 --rolls 4 --no-ask
```

What to look for:

| Script | Expect |
|---|---|
| `run_tuck.py` | `Before: tucked=False stowed=True ...`, `After:  tucked=True ...` |
| `run_swing.py --speed 2.0` | `downswing: asked 2.00 rad/s; measured peak 2.00 ...`; events include `hit` |
| `--stop-before-downswing` | `swing: called off before the downswing ...`, `Swing called off, club tucked`; the ball doesn't move |
| `measure_club.py` | five `Extension ... -> club head at ...` lines, `Fit slope: ... -1.0` |
| `calibrate_swing.py` | `Shot 1/2/3: ... stopped`, `Fit from 3 shots: distance = 0.18 * speed^2.07 ...` (the sim's physics) |
| `run_detection.py` | `Median (1.199, -0.399) ... seen on 5 of 5 frames` (truth (1.2, −0.4)); with `--pin`: `Median (1.498, -0.075) ... 5 of 5` (truth (1.5, −0.066)) |
| `go_to_goal.py` | `Nav2 done (final approach disabled): 7.4 cm, 3.8 deg from goal`, `Reached goal` (the fake Nav2 stops inside Nav2's tolerance, not on the goal) |
| `run_approach.py --check` | `Stance: ok`, `approach 1..N: ...`, `Lined up in N looks: heading +0.00 deg, ...`, `pre-swing check: ok` |
| `--driver nav2 --show` | the same through `Nav2: going to (...)`; `Check: the club face should be ...`; no `hit` in the events |
| `arc_box` | `Stance: an obstacle in the swing arc ...`, `Not driving`; with `--no-stance-check --swing 2.0`: `pre-swing check: N lidar returns in the swing arc`, `called off by the pre-swing check` |
| `run_search.py` | `Found the ball at (...) (how: hint)`, `(how: sweep)`, `(how: viewpoint; ... drove to (...))` |
| `run_hit_check.py` | `Hit check: 4 right, 0 wrong (0 false hits), 0 unsure` |

These only prove the scripts work end to end. The numbers come from the
simulator's own physics (its shots are shorter than R1's and don't curve left).

### 2.3 The logs and tools

Every test script writes a log in `output/games/<date>_<time>_<kind>/`.

```bash
python3 scripts/show_game.py                       # the newest log: summary and game.png
python3 scripts/analyze_tracks.py                  # how jumpy the logged tracks are (2.3 below)
python3 scripts/calibrate_swing.py --fit-only output/calibration/swings_<time>.csv --skip 8 12 --no-save
```

`analyze_tracks.py [logs] [--skip "stroke 8"] [--plot out.png]` reports each
tracked point's distance from a running median, along and across the camera's
line of sight, moving against still, and, with the head data logged since
P4, by head speed. It then suggests `tracker.HEAD_MOTION_SIGMA` (or says the
jumps don't follow the head). On R1's last run it gives 549 points, 3.4 cm
along / 5.7 cm across, and "no head data".

---

## 3. Testing on the robot, behaviour by behaviour

### 3.0 Setup (every session)

Bring: the **new club**, 2 golf balls, the bowling pin, a tape measure, a ruler
(for sliding the ball back 20 cm), masking tape, 2–3 boxes taller than 17 cm
(one at least 60 cm tall, for the search), calipers, and a laptop for the
numbers.

1. Power on, then in a terminal (every terminal needs
   `source ~/ament_ws/install/setup.bash` first):
   ```bash
   stretch_free_robot_process.py
   stretch_robot_home.py
   stretch_robot_stow.py
   cd ~/mini_golf && git checkout golf-planning && git pull
   python3 -m pytest -q -p no:anyio -k "not sim"   # all must pass (the sim runs aren't needed here)
   ```
2. Check `config/course.yaml`: `use_map: false` (test room) and
   `test_room_driver: odom_drive` (3.6 decides whether to switch to `nav2`).
3. **Mark the start on the floor** with tape (a cross under the middle of the
   base and a line for its heading) *before* starting T1. The odometry origin
   (`odom`) is where the driver starts, so with the robot on the mark, odom is
   x forward along the line, y left, from the cross. `--ball`, `--target`,
   `--pin` and `--hint` below are in odom: measure them from the cross. If the
   driver restarts, put the robot back on the mark first.
4. **T1** (leave running), in the test room **without the map**:
   ```bash
   ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py use_map:=false
   ```
   Wait for `Managed nodes are active` (once: there is no localization
   lifecycle with `use_map:=false`). Over SSH add `use_rviz:=false`. If this
   launch doesn't come up, use the plain launch (no `use_map`) as in R1, skip
   3.6, and keep `odom_drive`.
5. **T2** (leave running): `ros2 launch stretch_core d435i_low_resolution.launch.py`.
6. **T3**: check both are up:
   ```bash
   ros2 topic hz /scan_filtered          # ~7-10 Hz
   ros2 topic hz /camera/color/image_raw # ~15 Hz
   ```
7. **Put the new club in the gripper:** `python3 ~/mini_golf/scripts/give_club.py`
   (the arm rises, the claw faces out and opens for 3 s, `--open-time 5` for
   longer; then it closes and tucks). Watch the tuck with the new club: it must
   not touch the mast, the basket or the base (3.1 A repeats this).
8. Keep the run-stop within reach. Keep people and things at least 1.5 m clear of
   the robot's right side (the club) for anything that swings, and clear of
   the robot's path for anything that drives.

Run every command below in **T3** (and **T4** where it says so).

### 3.1 M2: the new club's fit and height

**A. Tuck from stowed:**
```bash
stretch_robot_stow.py      # only if the arm isn't stowed; it leaves the club in the gripper
python3 ~/mini_golf/scripts/run_tuck.py
```
- Expect `Before: tucked=False stowed=True ...`, the arm rising, the wrist turning
  in through the front, then `After:  tucked=True ...`. Exit code 0 (`echo $?`).
- Check: the new club never touches the robot, the mast or the basket. If the
  new club is longer than the old one, watch its bottom over the basket.

**B. Swing with no ball:**
```bash
python3 ~/mini_golf/scripts/run_swing.py
```
Watch the order: the arm extends; the club turns to the robot's **back** while
high; only then does it lower; it swings forward; **it rises first**, then
turns in and tucks. Check the lowered club clears the base and basket.

**C. The club's height at the swing**, next to a ball: put a ball out on the
robot's right side where the club hits (about 0.75 m out, level with the
middle of the base: the old club's spot; it will move if the new club is
different):
```bash
python3 ~/mini_golf/scripts/run_swing.py --stop-before-downswing
```
- The club lowers at the backswing side and the terminal waits.
- **Measure with a tape:** the gripper tip's height above the carpet (R1: 43
  cm) and the gap under the club head (R1: about 2 cm). The club must not
  touch the ball, base, basket or floor.
- While it waits, do 3.4 A in **T4** (the robot-body mask with the club
  lowered). Then press Enter in T3: it rises and tucks without hitting.
- **If the gap isn't ~2 cm:** the swing lift is `SWING_TIP_HEIGHT` (gripper
  tip height, `src/mini_golf/robot_specs.py`, now 0.43 m) + 0.06. Change
  `SWING_TIP_HEIGHT` by (2 cm − the gap you measured), and re-run C until the
  gap is about 2 cm. Write down the final value.

**D. Measure the new club** (tape, robot tucked or off): the length from the
gripper tip to the bottom of the club head (`CLUB_DROP`, the old one was
16 in = 40.6 cm), and the putter head's length along its face (the stance
check allows half of it past the ball's centre: `feasibility.CLUB_TOE`, now
0.05 m).

**E. (If time) Lowest wrist pitch** (R1 row 3, not checked): with the club
lowered (C), note whether `joint_wrist_pitch` can go below −1.57 without the
club or gripper touching anything (`stretch_xbox_controller`, small steps).

**Pass:** nothing touches anything, `run_tuck.py` exits 0, the club rises
before turning after the hit, and the club head clears the carpet by ~2 cm.

### 3.2 M1: downswing speed with the new club

No ball, area clear:
```bash
python3 ~/mini_golf/scripts/run_swing.py                # the driver's default speed
python3 ~/mini_golf/scripts/run_swing.py --speed 0.5
python3 ~/mini_golf/scripts/run_swing.py --speed 1.0
python3 ~/mini_golf/scripts/run_swing.py --speed 2.0
python3 ~/mini_golf/scripts/run_swing.py --speed 3.0
```
- Each logs `downswing: asked S rad/s; measured peak P rad/s, at impact I
  rad/s, took T s`. Note P and I.
- **Pass:** the measured speed rises with `--speed` (R1: within 1–3 % from
  1.0 to 2.5).
- If 3.0 is reached easily, try `MAX_DOWNSWING_SPEED` higher in
  `src/mini_golf/manipulation/swing.py` (carefully, 3.5 then 4) and note where
  it stops rising.
- Watch for the club slipping or twisting in the gripper at high speed (the
  new club is stiffer and may load the gripper differently); note the speed
  where it starts.

### 3.3 M3: measuring the new club

Room on the robot's right side, a ball and a ruler ready:
```bash
python3 ~/mini_golf/scripts/measure_club.py
```
1. `Keep the ball away from the club`: press Enter. The club lowers at the
   backswing side and turns slowly to straight out.
2. For each of 5 extensions: `Take the ball away from the club` (from the
   second one on), then `Extension E m: place the ball in line with the middle
   of the club face, 20 cm in front of it`. The robot hides a ball that touches
   the club from the camera, so put it **20 cm forward (+x, towards the robot's
   front)**, measured straight forward from the club face to the near side of
   the ball, level with the middle of the face. Press Enter. It logs
   `Extension E m: ball at (...) -> club head at (x, y) in base_link; ...`.
3. At 0.20 m: slide the ball ~10 cm along the face, keeping it 20 cm in front:
   it logs the face angle.
4. `Take the ball away`. The club rises and tucks. It logs `Fit slope: ...
   (expected about -1)` and writes `config/club.yaml`.

**Pass:** a slope of about −1. Note the club head at 0.20 m (R1, old club:
(−0.006, −0.747)) and the face angle (R1: ~0). From now on every script uses
the new `club.yaml`.

### 3.4 P2: ball detection and the robot-body mask

**A. The mask with the club lowered** (during 3.1 C, while `run_swing.py
--stop-before-downswing` waits; or during `measure_club.py`'s first prompt). In
**T4**:
```bash
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 5
```
- Open `output/debug/debug_body.png`: the camera picture with the mask tinted
  red. **Check:** the red covers the arm, the wrist (with its white marker), the
  gripper and the club, and not the floor around where the ball would be.
- Put a ball 20 cm in front of the club head (as in 3.3): it must still be
  found (`Median (...) ... seen on 5 of 5 frames`).
- Nothing on the robot may be reported as the ball (no `find_ball -> (...)`
  near the arm when there's no ball out).
- If the red misses part of the robot, or covers too much floor: the radii
  are `PARTS` and `CLUB_*` at the top of `src/mini_golf/perception/robot_body.py`.

**B. Accuracy, spread and range** (R1 rows 11, 12), club tucked: put the ball
at about 0.5, 1, 2 and 3 m (tape-measure its `base_link` position: x forward, y
left from the middle of the base), then each time:
```bash
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20
```
Note the median against the tape and the spread. Then move the ball further
out until it's no longer seen on most frames: note that distance.

**C. The ball touching the pin** (R1 row 13: never found in R1; the pin width
is now right in `course.yaml`): stand the pin 1.0 m ahead, the ball touching
it on the robot's side or to one side:
```bash
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20 --pin 1.0 0.0
```
Note `seen on N of 20`. If it is still 0, note it and move on: the hit check
(P5) doesn't need it.

### 3.5 M4 + P4: calibrating the swing with the new club

Needs 3.3 done (`config/club.yaml` places the ball), and 3.5+ m of open floor
in front of the robot. The slow speeds are new: with R1's club 1.0 rad/s
already rolled 1.1 m, and short putts near the pin need less.
```bash
python3 ~/mini_golf/scripts/calibrate_swing.py --speeds 0.6 0.8 1 1.5 2 2.5 --repeats 3
```
1. For each shot: `Place the ball D m out on the robot's right side, 20 cm in
   front of where the club head hits ...`. Place it, press Enter; follow `Ball
   is N cm off: move it ...` until `Ball in place`. Then `Now slide the ball
   straight back 20 cm ...`: slide it back along a ruler and press Enter.
2. Step back. The robot swings and follows the ball, then logs `Shot k: speed S
   rad/s (measured at impact I): stopped, D m, A deg from straight ahead`.
3. **On 3 of the shots** (a slow, a medium, a fast one), before fetching the
   ball, tape-measure where it really stopped from the floor cross (odom) and
   compare with the logged rest (`show_game.py` prints it): R1 row 23, the
   tracker's stop-point error.
4. Note any shot that ended `lost`, or where the robot followed something
   that wasn't the ball (it would show the robot-body mask missing something).
5. Type `s` at a prompt to stop early: it still fits what it has.
6. At the end: `Fit from N shots: distance = k * speed^p (up to X m at Y
   rad/s), deceleration a m/s^2, direction B +/- C deg, distance +/- E %`, and
   `config/swing_calibration.yaml` is written.

18 shots take about 35–45 min. **Pass:** distance rises smoothly with speed;
the scatter is not much worse than R1's 14 %. The bias B is the important
number: R1's club gave +28.5°; every stance now turns by B.

If some shots were bad (lost, or a person bumped the ball), refit without them:
```bash
python3 ~/mini_golf/scripts/calibrate_swing.py --fit-only output/calibration/swings_<time>.csv --skip N M
```

Then the tracks (no robot needed; can wait until after the session):
```bash
python3 ~/mini_golf/scripts/analyze_tracks.py output/games/<time>_calibration --plot output/track_analysis.png
```
Note what it says: the rms along and across, and `suggest
tracker.HEAD_MOTION_SIGMA = ...` or "the jumps barely follow the head's
motion".

### 3.6 N1: Nav2 in the test room

T1 is running with `use_map:=false` (3.0). First check the static transform:
```bash
ros2 run tf2_ros tf2_echo map odom      # translation 0 0 0, rotation 0 0 0 1; Ctrl-C
```
Put a box (taller than 17 cm) about 1.5 m straight ahead of the robot, and
send a goal 3 m ahead, past it (odom):
```bash
python3 ~/mini_golf/scripts/go_to_goal.py 3.0 0.0 0.0
```
- In RViz (fixed frame `map`), the global costmap fills in from the lidar
  round the robot, and the plan goes round the box.
- Expect `Nav2: going to (3.00, 0.00, 0.00)`, then `Nav2 done ...: N cm, M deg
  from goal` and `Reached goal`. Note N and M (Nav2 allows 15 cm and 14°).
- Drive back: `go_to_goal.py 0.0 0.0 0.0` (round the box again).

**Pass:** it plans round the box and reaches the goal both ways. Then set
`test_room_driver: nav2` in `config/course.yaml` (or use `--driver nav2` per
run in 3.7 and 3.8). If it fails, keep `odom_drive` and note what happened.

### 3.7 G2, N2, N4, N5: lining up for a shot (no swing)

Needs 3.3 and 3.5 done (the stance uses the new club and bias). Put the robot
on the floor cross, the pin about 3.5 m ahead (`--target` in odom), and the ball
somewhere between, to the right.

**A. The stance check refuses a blocked shot:** put a small box (taller than
17 cm, ~10 cm across) about 25 cm from the ball towards the pin, where the
club's follow-through goes (the follow-through curves round the wrist, so it
passes roughly along the ball-to-pin line here):
```bash
python3 ~/mini_golf/scripts/run_approach.py --target 3.5 0.0
```
Expect `Stance: an obstacle in the swing arc ...` (or `no room for the base
...`) and `Not driving: ...`. The robot doesn't move. Remove the box.

**B. Lining up from three angles:** for three ball positions (e.g. 1.5 m ahead
and 1 m right; 1.5 m ahead and 0.5 m left; 1 m to the right and slightly
behind). Clear the floor of other white things (since R2 it stops if it sees more
than one ball-like thing; `--ball X Y` says which is the ball, and is checked with
the camera, so it can be rough):
```bash
python3 ~/mini_golf/scripts/run_approach.py --target 3.5 0.0 --show --check
```
1. `Pin at (...) ... (from camera+lidar)`; then it finds the ball (or `Ball
   checked: ...`), logs the shot pose, `Stance: ok`, and drives to the staging
   pose with the club tucked, round the ball: `staging: driving to (...)`. It
   must never touch the ball.
2. Then `approach 1: ball (...) in base_link, heading ... off, extension ...:
   rotate / extend / translate / sidestep ...` for each small move, then
   `approach: blind move 20.0 cm forward, odometry says ... cm` and `Lined up
   in N looks: heading ..., ball ... cm along / ... cm to the side at the last
   look, extension E m, ...`. Note N, the errors and E.
3. `--check`: `pre-swing check: ok`.
4. `--show`: the club lowers at the backswing side and turns slowly to 6 cm
   behind the ball. `Check: the club face should be level with the ball ...`:
   **measure with a tape** the gap between the face and the ball (expect ~6 cm)
   and how far the face's middle is off the ball's middle sideways (expect
   under ~1–2 cm). Press Enter: it rises and tucks.
5. Watch the arm during the small moves: the arm is out to the side (tucked
   club) and the base makes small turns and steps. Note if an extension near
   0.10 m brings the club's arc close to the base (`SWING_EXTENSION_RANGE`).

**C. The pre-swing check refuses a box in the arc:** after a `Lined up` with
the club tucked, put a box where the follow-through goes (25–40 cm in front of
the club head), then run the check alone:
```bash
python3 ~/mini_golf/scripts/run_approach.py --target 3.5 0.0 --check --no-stance-check
```
(it lines up again from where it is) Expect `pre-swing check: N lidar returns
in the swing arc ...`. Remove the box and run it again: `pre-swing check: ok`.

**D. With Nav2** (if 3.6 passed): repeat one position of B with `--driver nav2`.
The drive goes through Nav2 with the ball marked (`ball_obstacle: telling Nav2
the ball is at ...`).

**Pass:** lined up every time; the tape agrees with the logged errors within
~1–2 cm; the base never touches the ball; the checks refuse the boxes.

### 3.8 P6 + N3: searching from a hint

The robot on the cross, positions in odom:
```bash
python3 ~/mini_golf/scripts/run_search.py --hint 2.0 -0.5                 # 1. the ball near (2.0, -0.5)
python3 ~/mini_golf/scripts/run_search.py --hint 2.0 1.0                  # 2. the ball near (2.0, -0.5) again: the hint is wrong
python3 ~/mini_golf/scripts/run_search.py --hint 3.0 0.0 --spread 0.15  # 3. the ball at (3.0, 0.0), behind the tall box at (2.3, 0.0)
```
1. Expect `Found the ball at (...) (how: hint; 1 places looked at ...)`.
2. Expect `search: not near the hint; sweeping`, then `(how: sweep)` (the
   base may turn).
3. Use the tall box (at least 60 cm tall and 50 cm wide) so the camera can't
   see over or past it: it only drives if **none** of the places round the hint
   are in view (the small `--spread` keeps them all behind the box). Expect
   `search: out of view from here; driving to (...) to look`, a drive to the
   side (odometry only picks spots it can reach in a straight line), then
   `(how: viewpoint; ...)`. With `--driver nav2` (3.6 passed) it can go round
   things. If it sweeps instead of driving, part of the hint area was in view
   past the box: note it and try a wider box or a smaller `--spread`.
- Also once with no ball anywhere and without `--no-ask`: `HELP NEEDED: ball
  not found ...`; put the ball in view, press Enter: `(how: help)`.

**Pass:** found every time; the drive never touches the box or the ball.

### 3.9 P5: did the ball touch the pin?

Stand the pin 2 m ahead of the cross (odom (2.0, 0.0)); the robot doesn't drive:
```bash
python3 ~/mini_golf/scripts/run_hit_check.py --pin 2.0 0.0 --rolls 10
```
- It finds the pin (`Pin at (...) in odom (from camera+lidar)`), then for each
  roll asks you to put the ball ~1 m short of the pin, in view.
- When the log says `Tracking: roll the ball now`, roll it **into the pin**,
  **just past it** (about 5 cm from its edge), or **well past it**: about a
  third each, in any order.
- It logs `hit check: HIT / MISS / UNSURE: <reason>` (on UNSURE it asks you
  y/n). Then type what really happened (`y` touched, `n` didn't).
- The last line: `Hit check: N right, M wrong (K false hits), U unsure`.

**Pass:** most right, **no false hits** (a false hit would end a game early).
Note the unsure ones and their reasons (the thresholds are at the top of
`src/mini_golf/game/hit.py`).

### 3.10 If time: the rest of R1's list

- **P3, the pin** (R1 rows 19, 20): `run_target_detection.py --at 2.0 0.0 --n
  20`: note the spread of the camera and lidar readings. Then put a white box
  near the expected spot instead of the pin: it must not be accepted.
- **P4, behind a box by hand** (R1 row 24's error): `run_track.py`, roll the
  ball behind a box: `LOST` with a predicted rest; tape-measure where it really
  stopped.
- **P1, the look-at error** (R1 row 8): `run_look_at.py 1.0 -0.5`, note `N deg
  from the image centre`.
- **F2, the obstacle map**: `run_obstacle_map.py` with 2–3 boxes; check
  `output/obstacles/grid.png`.
- **A first shot after the approach** (a preview of R3; area clear):
  `run_approach.py --target 3.5 0.0 --check --swing 1.5`. It lines up, runs the
  pre-swing check, swings at 1.5 rad/s with the extension it chose, and tucks.
  Note where the ball went relative to the pin (the bias should send it
  towards it).

---

## 4. The R2 checklist

Times are rough. Do the steps in order: later ones depend on earlier ones (3.3
and 3.5 write the files 3.7 uses). Skip optional steps if time is short.

**Before the session (any computer):**

- [ ] `git pull` on `golf-planning`; `python3 -m pytest -q -p no:anyio` passes
- [ ] Every command in 2.2 ends as expected
- [ ] Print or open section 5 to fill in

**On the robot:**

| ✓ | # | Step | Section | Time |
|---|---|---|---|---|
| [ ] | 0 | Setup: free, home, stow, pull, pytest, floor cross, T1 (`use_map:=false`), T2, topic check, `give_club.py` with the new club | 3.0 | 20 min |
| [ ] | 1 | `run_tuck.py` from stowed | 3.1 A | 2 min |
| [ ] | 2 | `run_swing.py` with no ball: the order, the clearances | 3.1 B | 3 min |
| [ ] | 3 | `run_swing.py --stop-before-downswing` next to a ball: tape the heights; adjust `SWING_TIP_HEIGHT` if the gap isn't ~2 cm. Meanwhile in T4: the mask (3.4 A) | 3.1 C, 3.4 A | 15 min |
| [ ] | 4 | Tape the new club's length and the putter head's length | 3.1 D | 3 min |
| [ ] | 5 | `run_swing.py` default, `--speed` 0.5, 1, 2, 3 (and higher if it keeps rising); slipping | 3.2 | 10 min |
| [ ] | 6 | `measure_club.py` (writes `config/club.yaml`) | 3.3 | 15 min |
| [ ] | 7 | `run_detection.py --n 20` at 0.5/1/2/3 m and the furthest range; with `--pin` touching the pin | 3.4 B–C | 15 min |
| [ ] | 8 | `calibrate_swing.py --speeds 0.6 0.8 1 1.5 2 2.5 --repeats 3` (writes `config/swing_calibration.yaml`); tape 3 rest points | 3.5 | 35–45 min |
| [ ] | 9 | `tf2_echo map odom`; `go_to_goal.py` round a box and back | 3.6 | 10 min |
| [ ] | 10 | `run_approach.py`: the stance refusal (A), three angles with `--show --check` (B), a box in the arc (C), with Nav2 (D) | 3.7 | 30 min |
| [ ] | 11 | `run_search.py`: near, wrong hint, behind the tall box, help | 3.8 | 15 min |
| [ ] | 12 | `run_hit_check.py --pin 2.0 0.0 --rolls 10` | 3.9 | 15 min |
| [ ] | 13 | (if time) P3 spread and white box; `run_track.py` behind a box; look-at error; obstacle map | 3.10 | 15 min |
| [ ] | 14 | (if time) one `run_approach.py --check --swing 1.5` | 3.10 | 5 min |
| [ ] | 15 | Copy the data off the robot, stow, shut down | 6 | 10 min |

If something fails, note the command, the last ~20 log lines and what you saw,
and move on to the next step that doesn't depend on it:
- **Steps 1–5** only need the arm. If the new club doesn't fit (1–3), stop and
  fix that first: everything after depends on it.
- **Step 7** only needs the camera; **9** only Nav2; **11** (wrong-hint and help
  cases) and **12** don't need 6 or 8.
- **Step 10** needs 6 and 8 (club and bias). Without 8, the stance uses R1's
  bias: it still lines up, just facing the old angle.

---

## 5. The numbers R2 should fill in

Fill these in during the session. Afterwards they go into the code or config
named in the last column (section 6), and into `PLAN.md`.

| # | What | From | Value | Goes into |
|---|---|---|---|---|
| 1 | New club: the tuck and `give_club.py` clear the mast, basket and base? (yes/no, notes) | 3.0, 3.1 A | | `arm.TUCK_MIN_TIP_HEIGHT` / `LIFT_TOP` if not |
| 2 | Lowered club clears ball, base, basket and floor? (yes/no) | 3.1 B–C | | `swing.LOWER_YAW` if not |
| 3 | Gripper tip height (cm) and gap under the club head (cm) at the swing; the final `SWING_TIP_HEIGHT` | 3.1 C | tip: / gap: / final: | `robot_specs.SWING_TIP_HEIGHT` (now 0.43) |
| 4 | New club: gripper tip to the bottom of the club head (cm) | 3.1 D | | `robot_specs.CLUB_DROP` (now 40.6 cm) |
| 5 | Putter head length along the face (cm) | 3.1 D | | `feasibility.CLUB_TOE` = half (now 5 cm) |
| 6 | Lowest safe wrist pitch at swing height (rad), or "not checked" | 3.1 E | | `arm.MIN_WRIST_PITCH` (now −1.57) |
| 7 | Downswing speed, peak / at impact (rad/s), asked default, 0.5, 1, 2, 3 | 3.2 | def: / 0.5: / 1: / 2: / 3: | `PLAN.md` M1 |
| 8 | Highest speed reached before it stops rising (rad/s) | 3.2 | | `swing.MAX_DOWNSWING_SPEED` (now 3.0) |
| 9 | Speed where the new club slips or twists in the gripper (rad/s), or "never" | 3.2 | | `PLAN.md` M1 |
| 10 | Club head at 0.20 m (x, y), the fit slope, the face angle (°) | 3.3 | (auto) / slope: / angle: | `config/club.yaml` (written) |
| 11 | `debug_body.png`: mask covers arm, wrist, gripper, club, not the floor near the ball? Ball 20 cm in front of the club found? (yes/no, notes) | 3.4 A | | `robot_body.PARTS` radii if not |
| 12 | Detection: median error and spread at 0.5 / 1 / 2 / 3 m (cm) | 3.4 B | 0.5: / 1: / 2: / 3: | `PLAN.md` P2 |
| 13 | Furthest distance the ball is still seen (m) | 3.4 B | | `ball_search.MAX_LOOK_RANGE` (now 3.5) |
| 14 | Ball touching the pin, with `--pin`: seen on how many of 20 | 3.4 C | | `PLAN.md` P2 |
| 15 | Calibration: k, p, deceleration, bias ± scatter (°), distance scatter (%), shortest and longest roll (m) | 3.5 | k: / p: / a: / ± / % / min: / max: | `config/swing_calibration.yaml` (written) |
| 16 | Stop-point error, tape against the log (cm), slow / medium / fast | 3.5 | / / | `PLAN.md` P4; deceleration check (`tracker.DECEL`, now 0.4) |
| 17 | Lost shots, and any where the robot followed something else | 3.5 | | `PLAN.md` P2/P4 |
| 18 | `analyze_tracks.py`: rms along / across (cm), and its suggestion | 3.5 | / / | `tracker.HEAD_MOTION_SIGMA` (now 0.05) |
| 19 | N1: `map`→`odom` identity? Plans round the box? Final error (cm, °) out and back | 3.6 | / / | `course.yaml test_room_driver` |
| 20 | Stance check refused the box near the ball? (yes/no) | 3.7 A | | `PLAN.md` G2 |
| 21 | Approach, per angle: looks, logged errors at the last look (cm, °), extension, blind move odometry | 3.7 B | 1: / 2: / 3: | `PLAN.md` N4 |
| 22 | `--show` tape: face-to-ball gap (cm, expect 6) and sideways offset (cm), per angle | 3.7 B | 1: / 2: / 3: | `PLAN.md` N4 |
| 23 | Short extensions: did any swing arc come close to the base? Smallest extension used | 3.7 B | | `approach.SWING_EXTENSION_RANGE` (now 0.10–0.45) |
| 24 | Pre-swing check refused the box in the arc, and passed without it? (yes/no) | 3.7 C | | `PLAN.md` N5 |
| 25 | With Nav2: lined up? Base kept off the ball? | 3.7 D | | `PLAN.md` N2 |
| 26 | Search: how found (and time) for near / wrong hint / behind the box / help | 3.8 | / / / | `PLAN.md` P6, N3 |
| 27 | Hit check: right / wrong / false hits / unsure, out of how many | 3.9 | / / / of | `game/hit.py` thresholds if needed |
| 28 | (if time) Pin readings spread (cm) camera / lidar; white box accepted as the pin? | 3.10 | / / | `PLAN.md` P3 |
| 29 | (if time) Behind a box by hand: `LOST` with the predicted rest how far from the real one (cm)? | 3.10 | | `PLAN.md` P4 |
| 30 | (if time) Look-at error (°) | 3.10 | | `PLAN.md` P1 |
| 31 | (if time) First shot after the approach: where it went relative to the pin | 3.10 | | `PLAN.md` (R3 preview) |
| 32 | Anything that failed, with the command and log | all | | `PLAN.md` change log; issues to fix |

---

## 6. After the session

1. **Copy the data** off the robot. None of `output/` is in git:
   ```bash
   tar czf ~/r2_output_$(date +%Y%m%d).tgz -C ~/mini_golf output
   ```
   Keep it outside the repo (or attach it somewhere), not committed.
2. **Commit the measured files** on a branch from `golf-planning` (for example
   `gp-r2-results`): `config/club.yaml`, `config/swing_calibration.yaml` (refit
   with `--skip` first if some shots were bad), and `config/course.yaml` if
   `test_room_driver` changed.
3. **Put the numbers into the code** (section 5, last column):
   - `robot_specs.py`: `SWING_TIP_HEIGHT`, `CLUB_DROP`;
   - `arm.py`: `MIN_WRIST_PITCH`, and the tuck limits if the new club needed it;
   - `swing.py`: `MAX_DOWNSWING_SPEED`;
   - `feasibility.py`: `CLUB_TOE`; `approach.py`: `SWING_EXTENSION_RANGE`;
   - `tracker.py`: `HEAD_MOTION_SIGMA` (from `analyze_tracks.py`), and `DECEL`
     if the taped stop points show the calibration's deceleration is right;
   - `robot_body.py`: the radii, if `debug_body.png` showed a problem;
   - `ball_search.py`: `MAX_LOOK_RANGE`, if the detection range differs.
   Run the tests again afterwards (`python3 -m pytest -q -p no:anyio`).
4. **Update `PLAN.md`**: the "Robot-tested" column of section 3 for everything
   that passed, an "R2 results" table in section 8 like R1's, the numbers under
   each work package, and a change-log line.
5. **Merge to `main`** only the packages that have passed on the robot (`PLAN.md`
   rule 8).
6. **Look at the logs** to plan R3: `show_game.py` on the approach, search, hit
   check and calibration runs; `analyze_tracks.py` on the calibration. The
   calibration (especially the new bias and the slow speeds) is what G3 needs.
