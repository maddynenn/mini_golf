# R1: first robot session

How to test everything built since the restructure: first without the robot,
then on it in robot session R1. The checklist and the sheet for the numbers to
record are at the end (sections 4 and 5). `PLAN.md` has the full design; this
file is the practical guide.

Contents:

1. What is waiting to be tested on the robot
2. Testing without the robot
3. Testing on the robot, behaviour by behaviour
4. The R1 checklist (what order to run things in)
5. The numbers R1 should fill in
6. After the session

---

## 1. What is waiting to be tested on the robot

All of these are "Code ready" in `PLAN.md`: they pass the offline tests and
run in the simulator, but nothing has been run on the robot yet.

| ID | Behaviour | Test script | Needs the robot for |
|---|---|---|---|
| F1 | Target (pin) settings, world-frame helpers | `set_target.py`, any script | Nothing new: it's used by everything else |
| F2 | Obstacle map: map walls plus what the lidar sees | `run_obstacle_map.py` | Real lidar returns, boxes appearing where they really are |
| F4 | Asking for help: tuck, stop, wait for a key press | `run_help.py` | The tuck before asking |
| F5 | Game log, `show_game.py` | Written by `run_track.py` and `calibrate_swing.py` | Nothing: check the logs after the session |
| M1 | Downswing speed control | `run_swing.py --speed S` | Whether the real wrist actually speeds up, and its top speed |
| M2 | Safe club lowering, tuck after the swing, never drive with the club out | `run_swing.py`, `run_tuck.py` | That the club clears the ball, base, basket and floor |
| M3 | Club head position for any arm extension | `measure_club.py` | The real club's position (writes `config/club.yaml`) |
| M4 | Swing calibration: speed to distance and direction scatter | `calibrate_swing.py` | The real floor and swing (writes `config/swing_calibration.yaml`) |
| P1 | Pointing the head; following without blocking | `run_look_at.py` | The real head and camera |
| P2 | Ball detection relative to the robot, next to the pin, measured | `run_detection.py --frame base_link` | Real accuracy and spread |
| P3 | Pin detection with the camera and lidar | `run_target_detection.py --at X Y` | Real range, repeatability, smallest push noticed |
| P4 | Tracking the rolling ball | `run_track.py` | Real tracking speed and accuracy |
| G1 | Ball roll model | None | Nothing in R1. It is tuned from R3's logged shots |
| F3 | The simulator | `sim_run.py` | Nothing: it is the "without the robot" tool |

Two driver facts shape these tests (found while building P4):
- **One goal at a time.** The driver runs one motion goal at a time, so the head
  can't move while the arm does.
- **Tracking starts late.** Tracking starts only after the downswing has
  finished, and the club stays down until the ball stops. A tracked shot
  therefore has a blind spot at the start.

---

## 2. Testing without the robot

Do all of this on any computer with ROS Humble and the workspace (`~/ament_ws`),
**before** robot time, so the session only runs scripts.

```bash
source ~/ament_ws/install/setup.bash
cd ~/mini_golf
git checkout golf-planning && git pull
```

### 2.1 Unit tests (about 10 s)

```bash
python3 -m pytest -q -p no:anyio
```

All tests should pass (228 when this was written). `-p no:anyio` is needed on
the robot's computer and harmless elsewhere.

### 2.2 Every R1 script in the simulator

`scripts/sim_run.py` runs a script, unchanged, against a simulated robot: arm,
head, camera, lidar, base, a ball, a pin and boxes. A simulated person answers
the prompts. See `docs/simulator.md`. It uses its own ROS domain and publishes
nothing, so it can't move a real robot. Don't run it on the robot's computer while
someone is using the robot, though.

Run each of these. Each should end with `sim: exit code 0`:

```bash
python3 scripts/sim_run.py --speed 4 run_tuck.py
python3 scripts/sim_run.py --speed 4 run_help.py --choices y n
python3 scripts/sim_run.py --speed 4 --scenario club run_swing.py --speed 2.0
python3 scripts/sim_run.py --speed 4 --scenario club run_swing.py --stop-before-downswing
python3 scripts/sim_run.py --speed 4 run_look_at.py 1.2 -0.4
python3 scripts/sim_run.py --speed 4 run_detection.py --frame base_link --n 5
python3 scripts/sim_run.py --speed 4 --scenario pin_touch --pin 1.0 0.0 --ball 1.0 -0.057 run_detection.py --frame base_link --n 5 --pin 1.0 0.0
python3 scripts/sim_run.py --speed 4 --scenario boxes run_target_detection.py --at 3.5 0.0 --move-test
python3 scripts/sim_run.py --speed 3 run_track.py
python3 scripts/sim_run.py --speed 4 --scenario club run_track.py --swing --speed 2.0
python3 scripts/sim_run.py --speed 5 --scenario empty measure_club.py --no-save
python3 scripts/sim_run.py --speed 5 --scenario empty calibrate_swing.py --speeds 1 2 2.5 --repeats 1 --no-save
python3 scripts/sim_run.py --speed 4 --scenario boxes run_obstacle_map.py
```

What to look for in the output:

| Script | Expect |
|---|---|
| `run_tuck.py` | `After: tucked=True` |
| `run_help.py` | `HELP NEEDED: ...`, then `Answer: 'y'` |
| `run_swing.py --speed 2.0` | `downswing: asked 2.00 rad/s; measured peak 2.00 ...`, then `Swing done`; events include `hit` |
| `--stop-before-downswing` | `Swing called off, club tucked`; the ball doesn't move |
| `run_look_at.py` | `Ball at (1.20, -0.39) in base_link, ~0.5 deg from the image centre` |
| `run_detection.py` | `Median (1.197, -0.398) ... seen on 5 of 5 frames` (truth (1.2, −0.4)); next to the pin with `--pin`: `Median (0.995, -0.06x) ... seen on 5 of 5` (truth (1.0, −0.057)) |
| `run_target_detection.py` | `camera (...) lidar (...) -> ... from camera+lidar`; the move test logs each 1/2/3 cm push |
| `run_track.py` | `STOPPED: ...`, stopped within ~1 cm of the sim's final `ball (...)` |
| `run_track.py --swing` | `STOPPED`, ~1.8 m from the start |
| `measure_club.py` | Five `Extension ... cm off` lines, `Fit slope: ... -1.0` |
| `calibrate_swing.py` | `Shot 1/2/3: ... stopped`, then `Fit from 3 shots: distance = ~0.46 * speed^2 ...` |
| `run_obstacle_map.py` | `... cells marked by the lidar`; the picture `output/obstacles/grid.png` shows the walls, two boxes and the pin |

The sim's results only prove the scripts work end to end. The numbers come
from the sim's own physics, not the real robot.

### 2.3 The logs

`run_track.py` and `calibrate_swing.py` write a log in `output/games/`. To see
the newest one:

```bash
python3 scripts/show_game.py
```

It prints each shot and saves `game.png` in that folder. A calibration can be
refitted from its saved shots without the robot:

```bash
python3 scripts/calibrate_swing.py --fit-only output/calibration/swings_<time>.csv --no-save
```

---

## 3. Testing on the robot, behaviour by behaviour

### 3.0 Setup (every session)

Bring: the putter (club), 2 golf balls, the bowling pin, a tape measure, masking
tape, 2–3 boxes taller than 17 cm, and a laptop to note the numbers.

1. Power on, then in a terminal (every terminal needs
   `source ~/ament_ws/install/setup.bash` first):
   ```bash
   stretch_free_robot_process.py
   stretch_robot_home.py
   stretch_robot_stow.py
   cd ~/mini_golf && git checkout golf-planning && git pull
   python3 -m pytest -q -p no:anyio          # all must pass
   ```
2. Check `config/course.yaml` has `use_map: false` (test room). R1 doesn't drive
   on the map.
3. **T1** (leave running): `ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py`.
   Wait for `Managed nodes are active` twice. Over SSH, add `use_rviz:=false`.
4. **T2** (leave running): `ros2 launch stretch_core d435i_low_resolution.launch.py`.
5. **T3**: check both are up:
   ```bash
   ros2 topic hz /scan_filtered          # ~7-10 Hz
   ros2 topic hz /camera/color/image_raw # ~15 Hz
   ```
6. Put the club in the gripper: run `python3 ~/mini_golf/scripts/give_club.py`
   (the arm rises, the claw faces out and opens for 3 s, then closes and tucks).
   Mark the robot's position on the floor with
   tape (a cross under the middle of the base and a line for its heading), so
   you can measure positions in `base_link`: x forward, y left, from the middle
   of the base.
7. Keep the run-stop within reach. Keep people and things at least 1.5 m clear of
   the robot's right side (the club) for anything that swings.

Run every command below in **T3**.

### 3.1 M2: safe lowering and tuck

**A. Tuck from stowed:**
```bash
python3 ~/mini_golf/scripts/run_tuck.py
```
- Expect `Before: tucked=False stowed=True`, the arm rising to the top, the
  wrist turning in through the front, then `After: tucked=True`. Exit code 0
  (`echo $?`).
- Check: the club never touches the robot, the mast or the basket.

**B. Swing with no ball:**
```bash
python3 ~/mini_golf/scripts/run_swing.py
```
Watch the order:
1. The arm extends.
2. The club turns to the robot's **back** while still high.
3. Only then does it lower until the gripper tip is 43 cm above the floor (lift 0.49 m).
4. It swings forward.
5. **It rises first**, then turns in and tucks.

- Check the lowered club clears the base and basket.
- Note the measured speed line: `downswing: asked default speed; measured peak ...`.

**C. Lowered next to a ball, no hit:** put a ball about 0.95 m out on the robot's
right side, level with the middle of the base. Then:
```bash
python3 ~/mini_golf/scripts/run_swing.py --stop-before-downswing
```
- The club lowers at the backswing side, and the terminal waits.
- Check the club doesn't touch the ball, base, basket or floor. Look from the
  side: the gripper tip should be 43 cm up and the club head just off the floor.
- Press Enter: it rises and tucks without hitting.

**D. Basket limits:** with the arm tucked, lower the lift slowly by hand or in
small steps (`stretch_xbox_controller`) and note where the club gets within
~2 cm of the basket. Write down `MIN_LIFT`. Also note whether the tucked arm
could retract further than 0.2 m without the club hitting the mast. If yes,
note the smallest safe extension (`TUCK_EXTENSION`).

**Pass:** nothing touches anything, `run_tuck.py` exits 0, and the club rises
before turning after the hit.

### 3.2 F4: asking for help

```bash
python3 ~/mini_golf/scripts/run_help.py
python3 ~/mini_golf/scripts/run_help.py --choices y n
```
- Start with the arm not tucked (for example after 3.1 C's lowered club, or
  after `stretch_robot_stow.py`): it should tuck first.
- Then `HELP NEEDED: this is a test...` is logged, and it waits. The message
  repeats every 30 s.
- Press Enter (or type `y` / `n` and Enter): `Answer: ...`.

### 3.3 M1: downswing speed

No ball, area clear:
```bash
python3 ~/mini_golf/scripts/run_swing.py --speed 0.5
python3 ~/mini_golf/scripts/run_swing.py --speed 1.0
python3 ~/mini_golf/scripts/run_swing.py --speed 2.0
python3 ~/mini_golf/scripts/run_swing.py --speed 3.0
```
- Each logs `downswing: asked S rad/s; measured peak P rad/s, at impact I rad/s,
  took T s`. Note P and I for each. `/joint_states` arrives at 15–30 Hz, so a
  short swing's peak is rough.
- **Pass:** the measured speed rises with `--speed`.
- If it stops rising, stretch_body is capping it: note where.
- If 3.0 is reached easily, try `MAX_DOWNSWING_SPEED` higher
  (`src/mini_golf/manipulation/swing.py`), carefully.
- Watch for the club slipping or flexing in the gripper, and note the speed
  where it starts.
- Optional: `--accel 8` to see whether a higher acceleration helps.

### 3.4 P1: pointing the head

Put the ball on the floor at a measured `base_link` position, then give that
position:
```bash
python3 ~/mini_golf/scripts/run_look_at.py 1.0 -0.5      # ahead, to the right
python3 ~/mini_golf/scripts/run_look_at.py 0.0 -0.95     # where the club hits
python3 ~/mini_golf/scripts/run_look_at.py -1.0 -0.5     # behind, on the right
```
- Each logs `Head: pan ..., tilt ...`, saves `output/look_at/look_at.png`
  (upright, red cross at the centre), and logs
  `Ball at (...) in base_link, N deg from the image centre`.
- **Pass:** N under ~3° at each point.
- Check the picture is upright, with the floor at the bottom.
- If the picture is sideways or upside down, `CAMERA_ROTATED_CCW` in
  `perception/head.py` (and the rotation in the debug pictures) is wrong: note
  it.

Then follow:
```bash
python3 ~/mini_golf/scripts/run_look_at.py --follow --seconds 30
```
Roll the ball slowly by hand. The head should keep it in view. Note the
fastest roll it keeps up with.

### 3.5 P2: ball detection relative to the robot

Put the ball at about 0.5, 1, 2 and 3 m from the robot (tape-measure its
`base_link` position each time):
```bash
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20
```
- Expect 20 `[i] find_ball -> (x, y)` lines, then `Median (x, y) in base_link,
  spread S cm, seen on N of 20 frames`.
- Note the median against the tape measure, and the spread.
- **Pass:** a spread of about 1 cm at 1 m and 3 cm at 3 m, and an error of a few cm.
- If the ball isn't seen, look at `output/debug/debug_color.png` and
  `debug_mask.png`, and the thresholds at the top of
  `src/mini_golf/perception/ball_detector.py`.

**Next to the pin:** stand the pin at a measured spot 1.0 m ahead, and put the
ball touching it (anywhere except straight behind it, where the pin hides it):
```bash
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20            # usually not found: one white blob
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 20 --pin 1.0 0.0
```
Then move both to 2.0 m and repeat with `--pin 2.0 0.0`.

- **Pass:** found with `--pin` on most frames at 1 m. Note `seen on N of 20` at
  1 m and at 2 m.
- In the simulator it was 10 of 10 at 1.0–1.3 m and about 3 of 10 at 1.9 m: at
  2 m the ball is only ~7 px across, and the pixels next to the pin are cleared
  to avoid false balls on the pin's edge.
- The position is biased ~5 mm away from the pin.

Also measure with calipers the pin's diameter about 2 cm above the floor
(where the ball touches it) and at 17 cm (lidar height).

### 3.6 M3: measuring the club

Room on the robot's right side, a ball ready:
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
   `Extension E m: ball at (...) -> club head at (x, y) in base_link; hand
   measurements say (...), D cm off`. The 20 cm is taken off x for you: the
   ball reads about 0.185, the club head about −0.015.
3. At 0.20 m: `Slide the ball ~10 cm along the club face, towards the club's
   end, keeping it 20 cm in front of the face`. Do that and press Enter. It logs
   the face angle (the 20 cm doesn't change it).

   To place the ball against the club instead (if the camera can see it), run
   `measure_club.py --ahead 0`.
4. `Take the ball away`. The club rises and tucks. The fit is logged
   (`Fit slope: ... (expected about -1)`) and `config/club.yaml` is written.

**Pass:** a slope of about −1, and the 0.20 m point within a few cm of
(−0.015, −0.954). Note the face angle. Commit `config/club.yaml` afterwards.

### 3.7 P3: finding the pin

Stand the pin at a measured `base_link` position, and keep other white things
more than 20 cm away from it:
```bash
python3 ~/mini_golf/scripts/run_target_detection.py --at 1.0 0.0
python3 ~/mini_golf/scripts/run_target_detection.py --at 2.0 0.5
python3 ~/mini_golf/scripts/run_target_detection.py --at 3.0 -0.5
```
- Each logs ten `[i] camera (x, y)  lidar (x, y)  -> (x, y) from S` lines (`-`
  = that sensor didn't see it), then `Seen on N of 10`. It saves
  `output/target/target.png`.
- Note how far each sensor sees it, and how much the readings vary.
- **Pass:** found to at least 3 m, readings within ~2 cm.
- Also put a white box near the expected spot instead of the pin: it should
  not be accepted.

**Smallest push noticed:**
```bash
python3 ~/mini_golf/scripts/run_target_detection.py --at 2.0 0.0 --move-test
```
Push the pin 1 cm, press Enter, then 2 cm, then 3 cm, then type `q`. Each line
logs `moved M cm (camera ..., lidar ...)`. Note the smallest push each sensor
reliably notices.

### 3.8 P4: tracking a ball rolled by hand

Ball on the floor in view, about 1 m from the robot:
```bash
python3 ~/mini_golf/scripts/run_track.py
```
- When the log says `Tracking: roll the ball now`, roll it away from the robot.
  Do one roll per run: slow, then medium, then fast.
- It ends with `STOPPED: N sightings in T s, fastest V m/s` and `... stopped at
  (x, y)`, or `LOST` (out of sight long enough to have stopped).
- Tape-measure where it really stopped. The positions are in `odom`; the
  robot hasn't moved, so `odom` is fixed to the floor during the session.
- Then roll it behind a box: it should end `LOST`, with a sensible last-seen
  point and predicted rest.
- **Pass:** keeps up with medium rolls, stop point within ~5 cm, sensible `LOST`.
- Note the fastest roll it followed (the logged `fastest`).

Each run saves `output/track/track_<time>.csv` and a log in `output/games/`.
Check one with `python3 ~/mini_golf/scripts/show_game.py`.

**Optional, a tracked swing** (the robot isn't lined up by itself yet): put the
ball where the club hits (0.95 m out on the right, level with the middle of the
base), then:
```bash
python3 ~/mini_golf/scripts/run_track.py --swing --speed 1.5
```
The head aims ahead, the club swings, and the head follows the ball while the
club stays down. Then the club tucks. Note how far from the start the first
sighting was (the blind spot): it's in the log's track.

### 3.9 M4: calibrating the swing (if 3.1–3.5 went well)

Needs 3+ m of open floor in front of the robot, and ideally `config/club.yaml`
from 3.6:
```bash
python3 ~/mini_golf/scripts/calibrate_swing.py --speeds 1 1.5 2 2.5 --repeats 3
```
1. For each shot: the robot hides the spot where the club head hits from the
   camera, so the ball is placed **20 cm in front of it (+x, towards the robot's
   front)** first. `Place the ball D m out on the robot's right side, 20 cm in
   front of where the club head hits ...`. Place it, press Enter. It measures and
   tells you how to move it (`Ball is N cm off: move it ...`) until it's within
   2 cm (`Ball in place`). Then `Now slide the ball straight back 20 cm ...`:
   slide it straight back 20 cm (a ruler on the floor helps) and press Enter. The
   shot's start is the camera's position minus the 20 cm; the tracker picks the
   ball up once it rolls into view. (`--ahead 0` = place it on the hit spot
   directly, if the camera can see it.)
2. Step back. The robot swings and follows the ball, then logs `Shot k: speed S
   rad/s ...: stopped, D m, A deg from straight ahead`. Fetch the ball.
3. Type `s` at a prompt to stop early: it still fits what it has.
4. At the end: `Fit from N shots: distance = K * speed^2 (up to X m at Y rad/s),
   deceleration a m/s^2, direction B +/- C deg, distance +/- E %`, and
   `config/swing_calibration.yaml` is written.

12 shots take about 20–30 min. **Pass:** the distance rises smoothly with speed.
Commit `config/swing_calibration.yaml`. If a shot ended `lost` it isn't used in
the fit. Refit later with `--fit-only` (2.3).

### 3.10 F2: the obstacle map

Put 2–3 boxes (taller than 17 cm) at measured spots within 4 m:
```bash
python3 ~/mini_golf/scripts/run_obstacle_map.py
```
- The robot turns once on the spot (the club is tucked first). After ~10 s it
  logs the marked cell count and saves `output/obstacles/grid.png`: a 10 m
  square, x to the right, y up, robot as a blue circle.
- **Pass:** each box's near side appears where it really is, and the room's
  walls show.

---

## 4. The R1 checklist

Times are rough. Do the steps in order: each one depends on the ones before it.
Skip optional steps if time is short.

**Before the session (any computer):**

- [ ] `git pull` on `golf-planning`; `python3 -m pytest -q -p no:anyio` passes
- [ ] Every command in 2.2 ends with `sim: exit code 0`
- [ ] Print or open section 5 to fill in

**On the robot:**

| ✓ | # | Step | Section | Time |
|---|---|---|---|---|
| [ ] | 0 | Setup: free, home, stow, pull, pytest, T1 nav launch, T2 camera, topic check, tape marks, club in gripper | 3.0 | 15 min |
| [ ] | 1 | `run_tuck.py` from stowed | 3.1 A | 2 min |
| [ ] | 2 | `run_swing.py` with no ball: watch the order | 3.1 B | 3 min |
| [ ] | 3 | `run_swing.py --stop-before-downswing` next to a ball | 3.1 C | 3 min |
| [ ] | 4 | Basket limits and tuck extension, measured by hand | 3.1 D | 10 min |
| [ ] | 5 | `run_help.py`, `run_help.py --choices y n` | 3.2 | 2 min |
| [ ] | 6 | `run_swing.py --speed` 0.5, 1, 2, 3 (no ball) | 3.3 | 10 min |
| [ ] | 7 | `run_look_at.py` at 3 points, then `--follow` | 3.4 | 10 min |
| [ ] | 8 | `run_detection.py --frame base_link --n 20` at 0.5/1/2/3 m, then with `--pin`; measure the pin with calipers | 3.5 | 15 min |
| [ ] | 9 | `measure_club.py` (writes `config/club.yaml`) | 3.6 | 15 min |
| [ ] | 10 | `run_target_detection.py --at` at 1/2/3 m, a white box, `--move-test` | 3.7 | 15 min |
| [ ] | 11 | `run_track.py` by hand: slow, medium, fast, behind a box | 3.8 | 15 min |
| [ ] | 12 | (optional) `run_track.py --swing --speed 1.5` | 3.8 | 5 min |
| [ ] | 13 | (if time) `calibrate_swing.py --speeds 1 1.5 2 2.5 --repeats 3` | 3.9 | 20–30 min |
| [ ] | 14 | `run_obstacle_map.py` with boxes | 3.10 | 5 min |
| [ ] | 15 | Copy the data off the robot, stow, shut down | 6 | 10 min |

If something fails, note the command, the last ~20 log lines and what you saw,
and move on to the next step that doesn't depend on it:
- **Steps 1–6** only need the arm.
- **Steps 7, 8, 10 and 14** only need the head, camera and lidar, so they work
  even if the swing has a problem.

---

## 5. The numbers R1 should fill in

Fill these in during the session. Afterwards they go into the code or config
named in the last column (section 6), and into `PLAN.md`.

| # | What | From | Value | Goes into |
|---|---|---|---|---|
| 1 | Club clears ball, base, basket and floor when lowered? (yes/no, notes) | 3.1 B–C | | `swing.LOWER_YAW` / `LIFT_HEIGHT` if not |
| 2 | Lowest lift that clears the basket with the arm tucked (m) | 3.1 D | | `arm.MIN_LIFT` (now 0.86: gripper tip 80 cm up) |
| 3 | Lowest wrist pitch at swing height (rad) | 3.1 D | | `arm.MIN_WRIST_PITCH` (now −1.57) |
| 4 | Smallest safe tucked extension (m), or "0.2 is the minimum" | 3.1 D | | `arm.TUCK_EXTENSION` (now 0.2) |
| 5 | Measured downswing speed (peak / at impact, rad/s) at asked 0.5, 1, 2, 3, and default | 3.3 | 0.5: / 1: / 2: / 3: / default: | `PLAN.md` M1 |
| 6 | Highest speed reached before it stops rising (rad/s) | 3.3 | | `swing.MAX_DOWNSWING_SPEED` (now 3.0) |
| 7 | Speed where the club slips or flexes in the gripper (rad/s) | 3.3 | | `PLAN.md` M1 |
| 8 | Look-at error (°) ahead / at the club / behind | 3.4 | / / | `PLAN.md` P1 |
| 9 | Picture upright, camera rotation right? (yes/no) | 3.4 | | `head.CAMERA_ROTATED_CCW` |
| 10 | Fastest hand roll the head followed (m/s, by eye) | 3.4 | | `PLAN.md` P1 |
| 11 | Ball detection: median error and spread at 0.5 / 1 / 2 / 3 m (cm) | 3.5 | 0.5: / 1: / 2: / 3: | `PLAN.md` P2 |
| 12 | Furthest distance the ball is still seen (m) | 3.5 | | `PLAN.md` P2 |
| 13 | Ball touching the pin, with `--pin`: seen on how many of 20 frames at 1 m / 2 m | 3.5 | / | `PLAN.md` P2 |
| 14 | Pin diameter at ~2 cm up (m) | 3.5 | | `course.yaml` `target_shape.diameter_at_ball_height` (now 0.07) |
| 15 | Pin diameter at 17 cm up (m) | 3.5 | | `target_detector.LIDAR_HEIGHT_FRACTION` = this ÷ 0.121 (now 0.88) |
| 16 | Club head at impact for each extension (x, y), and the fit slope | 3.6 | (auto) slope: | `config/club.yaml` (written by the script) |
| 17 | Club face angle (°) | 3.6 | | `config/club.yaml`; if not ~0, `shot_pose` must allow for it |
| 18 | Pin: camera range (m), lidar range (m) | 3.7 | camera: / lidar: | `PLAN.md` P3 |
| 19 | Pin readings spread (cm), camera / lidar | 3.7 | / | `PLAN.md` P3 |
| 20 | White box wrongly accepted as the pin? (yes/no) | 3.7 | | `PLAN.md` P3 |
| 21 | Smallest push noticed (cm), camera / lidar | 3.7 | / | `game/hit.py` `PIN_MOVED` (P5, planned ~2 cm) |
| 22 | Tracking: fastest roll followed (m/s, from `fastest`) | 3.8 | | `PLAN.md` P4 |
| 23 | Tracking: stop-point error against the tape measure (cm), slow / medium / fast | 3.8 | / / | `PLAN.md` P4 |
| 24 | Behind a box: `LOST` with a sensible predicted rest? Error (cm) | 3.8 | | `PLAN.md` P4 |
| 25 | Tracked swing: distance of the first sighting from the start (m) | 3.8 (opt.) | | `PLAN.md` P4 (the blind spot) |
| 26 | Calibration: K, deceleration (m/s²), direction bias ± scatter (°), distance scatter (%), longest shot (m) | 3.9 | K: / a: / ± / % / m | `config/swing_calibration.yaml` (written); deceleration also `tracker.DECEL` (now 0.4) |
| 27 | Obstacle map: boxes where they really are? (yes/no, error cm) | 3.10 | | `PLAN.md` F2 |
| 28 | Anything that failed, with the command and log | all | | `PLAN.md` change log; issues to fix |

---

## 6. After the session

1. **Copy the data** off the robot. None of `output/` is in git:
   ```bash
   # on the robot, or scp/rsync it to a laptop
   tar czf ~/r1_output_$(date +%Y%m%d).tgz -C ~/mini_golf output
   ```
2. **Commit the calibration files** (on a branch from `golf-planning`, for example
   `gp-r1-results`): `config/club.yaml` and `config/swing_calibration.yaml`.
3. **Put the numbers into the code** (section 5, last column).
   - These change `arm.py`: `MIN_LIFT`, `MIN_WRIST_PITCH` and
     `TUCK_EXTENSION`.
   - These change other modules: `MAX_DOWNSWING_SPEED`, `tracker.DECEL`,
     `LIDAR_HEIGHT_FRACTION` and `diameter_at_ball_height`.
   - Run the tests again afterwards.
4. **Update `PLAN.md`**:
   - fill in the "Robot-tested" column of section 3 for everything that passed;
   - record the numbers under each work package;
   - add a change-log line.
5. **Merge to `main`** only the packages that passed on the robot (`PLAN.md`
   rule 8).
6. **Look at the logs** to tune the next steps: `show_game.py` on the
   calibration and track runs.
