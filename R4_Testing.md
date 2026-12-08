# R4: four hours on the robot, single strokes then full games

**Ran on 2026-12-07** (single strokes only: games and the course were skipped
for time). The results are in `PLAN.md` section 8 ("R4 results"); the games
moved to `R5_Testing.md`, the course to R6. This file is kept as the record
of what R4 was.

R4 is the first time the robot plays real golf on its own. Each stroke
(`run_stroke.py`, G4) finds the ball and the pin, chooses the shot (G3),
drives, lines up, checks, swings, follows the ball and judges whether it
touched the pin. A game (`play.py`, G5) repeats strokes until a hit. All of it
passes the offline tests and the simulator; **none of it has run on the
robot.** `PLAN.md` section 8 has R1–R3's results.

In order:

| # | What | Where | Time |
|---|---|---|---|
| 0 | Setup, tests, terminal logs | test room | 15 min |
| 1 | R3's leftovers: the hit check, the search | test room | 20 min |
| 2 | Single strokes: a dry run, then the open, a lay-up, round a box, by a wall | test room | 60 min |
| 3 | Full games | test room | 45 min |
| 4 | Move to the course, localize, set the pin | WVH | 20 min |
| 5 | Full games on the course | WVH | 50 min |
| 6 | Copy the data | — | 10 min |

That leaves ~20 min spare. If something fails, **write down what you saw and
move on** to the next step that doesn't need it. Steps 1 and 2 don't depend on
each other. Step 3 needs step 2 to have hit the ball at least once. Step 5
needs step 4.

**You don't need to copy anything from the terminal.** Every script R4 runs
saves what's needed to work out afterwards what happened. That's in its folder
in `output/games/`, and T1's and T2's output goes to `output/sessions/` (see
"What gets saved" at the end). The tarball in step 6 is all that's needed. Only
what you **see and measure** has to be written down by hand, on the sheet in
section 4: where the ball really stopped, whether it really touched the pin,
anything odd the robot did.

---

## 1. Before the session (any computer, 10 min)

```bash
source ~/ament_ws/install/setup.bash
cd ~/mini_golf && git checkout golf-planning && git pull
python3 -m pytest -q -p no:anyio -k "not sim"      # ~15 s; all must pass
```

If there's time, the simulator runs (each should end `sim: exit code ...` with
the line shown):

```bash
python3 scripts/sim_run.py --speed 3 --scenario stroke_open run_stroke.py --target 2.5 0.0 --no-ask         # Stroke 1: HIT (or UNSURE)
python3 scripts/sim_run.py --speed 3 --scenario stroke_far play.py --target 4.5 0.5 --no-ask --max-strokes 4  # Game over: HIT after 2 stroke(s)
python3 scripts/sim_run.py --speed 3 --scenario hit_check run_hit_check.py --pin 2.0 0.0 --rolls 4 --no-ask  # 0 wrong (0 false hits)
```

**Bring:**
- the club, 2 balls, the pin;
- a tape measure and masking tape;
- one box taller than 17 cm (the lidar's height), ideally ~60 cm tall and
  30–50 cm wide;
- this sheet (section 4) to fill in.

---

## 2. On the robot

Positions in the test room are in **odom**, measured from a **tape cross**: x
forward, y left, in metres. Put the cross down first: a cross under the middle
of the base, and a line for its heading. Odom starts where the driver starts,
so **restart T1 with the robot on the cross whenever you put it back** (before
every stroke or game that gives `--target`).

### Step 0. Setup (15 min)

1. Start the robot:
   ```bash
   stretch_free_robot_process.py
   stretch_robot_home.py
   stretch_robot_stow.py
   cd ~/mini_golf && git checkout golf-planning && git pull
   ```
2. The tests, saved to a file:
   ```bash
   mkdir -p ~/mini_golf/output/sessions
   source ~/ament_ws/install/setup.bash
   cd ~/mini_golf && python3 -m pytest -q -p no:anyio -k "not sim" 2>&1 | tee output/sessions/pytest.txt
   ```
3. In `config/course.yaml`, set `use_map: false` and `test_room_driver: odom_drive`.
4. The robot on the tape cross.
5. **T1 (navigation)**, logged. Add `use_rviz:=false` over SSH:
   ```bash
   PYTHONUNBUFFERED=1 ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py use_map:=false 2>&1 | tee ~/mini_golf/output/sessions/t1_$(date +%H%M%S).log
   ```
6. **T2 (camera)**, logged:
   ```bash
   PYTHONUNBUFFERED=1 ros2 launch stretch_core d435i_low_resolution.launch.py 2>&1 | tee ~/mini_golf/output/sessions/t2_$(date +%H%M%S).log
   ```
7. **T3:** `python3 ~/mini_golf/scripts/give_club.py`. The club goes in the
   gripper and the arm tucks.
8. Clear 3.5 m in front of the robot of **anything white** other than the ball
   and the pin. Keep 1.5 m clear on the robot's right (the club swings there).

All the commands below run in **T3**. To restart T1, press Ctrl-C in T1 and run
the same command again (it writes a new log file; that's fine).

**At any prompt in T3:**
- `HELP NEEDED: ...`: do what it says, then press Enter, or type `s` and
  Enter to stop.
- `Did the ball touch the pin? ... Type y or n`: answer what really
  happened.

Every prompt and answer is saved.

### Step 1. R3's leftovers (20 min)

**A. The hit check (10 min).** The pin at **(2.0, 0.0)**, the robot on the
cross. It doesn't drive.
```bash
python3 ~/mini_golf/scripts/run_hit_check.py --pin 2.0 0.0 --rolls 6
```
For each roll:
1. Put the ball ~1 m short of the pin when asked.
2. At `Tracking: roll the ball now`, roll it **into the pin**, **just past it**
   (~5 cm from its edge) or **well past it**, two of each.
3. It judges `HIT` / `MISS` / `UNSURE`. Then type what really happened (`y` /
   `n`).

It keeps the score in its log. **A false hit is the one that matters:** tick
the sheet if you see one.

**B. The search (10 min).** The robot on the cross (restart T1), the tall box
at **(2.3, 0.0)**.
```bash
python3 ~/mini_golf/scripts/run_search.py --hint 2.0 -0.5                    # the ball at ~(2.0, -0.5): found at the hint
python3 ~/mini_golf/scripts/run_search.py --hint 3.0 0.0 --spread 0.15       # the ball at ~(3.0, 0.0), behind the box: it drives to see it
```
Tape where you put the ball each time.

### Step 2. Single strokes (60 min)

Each is `run_stroke.py`. The pin at the `--target` position, the ball where
it says (tape both), the robot on the cross (restart T1 first). **Tape where
the ball stopped** after each stroke, and note whether it really touched the
pin.

**A. A dry run (5 min).** It lines up but doesn't swing. This checks the
fixed approach (R3 crashed here):
```bash
python3 ~/mini_golf/scripts/run_stroke.py --target 2.5 0.0 --dry-run
```
- **Setup:** the pin at (2.5, 0.0), the ball at ~**(1.5, −0.7)**.
- **Expect:** the pin found, the ball found, the planned shots, the drive with
  the club tucked, `Ball re-measured from staging`, then a few small moves and
  `Lined up in N looks`, then `Stroke 1: LINED UP (dry run)`.
- **Watch:** the arm must stay tucked while it looks, and **the base must not
  touch the ball.**

**B. In the open, 1.2 m (15 min, 2–3 strokes).** The same layout, swinging:
```bash
python3 ~/mini_golf/scripts/run_stroke.py --target 2.5 0.0
```
It should aim straight at the pin and end `Stroke 1: HIT`, `MISS`, or
`UNSURE` (then it asks you). Do it 2–3 times (robot back on the cross, restart
T1). After each, tape where the ball stopped.

**C. A lay-up, 2.3 m (10 min).** The pin at **(3.5, 0.0)**, the ball at
~(1.2, −0.5).
```bash
python3 ~/mini_golf/scripts/run_stroke.py --target 3.5 0.0
```
The longest roll is ~1.8 m, so it should hit hard towards the pin and stop
short of it. Tape where it stopped.

**D. Round a box (15 min), with Nav2.**
- **Setup:** the ball at ~**(1.0, −0.6)**, the pin at **(3.0, −0.6)**, the tall
  box between them at **(2.0, −0.6)**.
- **Command:**
  ```bash
  python3 ~/mini_golf/scripts/run_stroke.py --target 3.0 -0.6 --driver nav2
  ```
- **Expect:** the planned shots go round the box (not through it), and the
  drive goes round the ball. If the stance check refuses every direction, it
  says so and stops: write it down.
- **If the box is closer than the first look showed** (its far side can't be
  seen from the cross): with the club lowered, `pre-swing check: N lidar
  returns in the swing arc ...`, the club rises and tucks, then `stroke:
  something is in the swing arc: the lidar's view from here adds N obstacle
  cells to the map; planning again ... (re-plan 1 of 2)`, new `shot 1: ...`
  lines and a new `staging: driving to ...`: it lines up again and swings.
  After 2 re-plans it stops (`... something is still in the swing arc`). With
  no direction left it says `No shot: ... stuck` and asks for the ball to be
  moved. Note which happened, and tape where it stood for the swing.

**E. The ball by a wall (10 min).** Put the ball ~5 cm from a wall (or the
box's side), ~1.2 m ahead-right of the robot, and the pin 2 m from it in the
open. Give the pin with `--target`. Run step B's command with your
`--target`.
- **Expect:** `No shot: ... the ball is stuck` and `HELP NEEDED: the ball at
  (...) is stuck ...`. Move the ball ~40 cm out from the wall and press Enter:
  the stroke ends `STUCK`.
- **Then** run it again with the ball 40 cm out. It should play away from the
  wall.

### Step 3. Full games in the test room (45 min)

```bash
python3 ~/mini_golf/scripts/play.py --target X Y --max-strokes 8
```

The robot plays strokes until the ball touches the pin. Between strokes the
log says `Game: stroke N: RESULT, D m from the pin`. It ends `Game over: HIT
after N stroke(s)` (or `STOPPED` / `MAX STROKES` and why).

During a game:
- **Don't touch the ball** unless it asks.
- **Tape where it stopped after each stroke** if you can do it without
  touching it.
- **If it judges HIT,** note whether it really touched the pin.

Games, each with the robot on the cross (restart T1):

| Game | Pin (`--target`) | Ball | Extra |
|---|---|---|---|
| 1 | (2.5, 0.0) | ~(1.5, −0.7) | open floor |
| 2 | (3.5, 0.5) | ~(1.0, −0.5) | open floor, needs 2+ strokes; add `--driver nav2` |
| 3 | (3.0, −0.6) | ~(1.0, −0.6) | the box at (2.0, −0.6); `--driver nav2` |

If a game stops with `STOPPED (... failed strokes in a row)` or `not found`,
write the reason on the sheet and go on to the next game.

### Step 4. On the course: localize and set the pin (20 min)

1. Move the robot to the WVH course the usual way. The club can stay in
   (tucked: `python3 ~/mini_golf/scripts/run_tuck.py`). Or take it out and
   use `give_club.py` again at 7.
2. In `config/course.yaml`, set `use_map: true`.
3. **T1:** restart **without** `use_map:=false` (with RViz if you can: it's
   needed to set the pose):
   ```bash
   PYTHONUNBUFFERED=1 ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py 2>&1 | tee ~/mini_golf/output/sessions/t1_course_$(date +%H%M%S).log
   ```
   T2 keeps running.
4. **The check refuses a wrong pose** (2 min): in RViz, set **2D Pose
   Estimate** ~1 m away from where the robot really is.
   ```bash
   python3 ~/mini_golf/scripts/check_localization.py     # expect NOT LOCALIZED
   ```
5. Set **2D Pose Estimate** properly: click where the robot is and drag the
   way it faces. The red laser points should land on the walls.
   ```bash
   python3 ~/mini_golf/scripts/check_localization.py     # repeat 5 until LOCALIZED
   ```
6. Put the pin down on the course and click it in RViz with **Publish
   Point**:
   ```bash
   python3 ~/mini_golf/scripts/set_target.py --once
   ```
7. `give_club.py` if the club came out.

### Step 5. Full games on the course (50 min)

The ball 1–2 m from the robot, in view (ahead-right), the pin set in step 4:
```bash
python3 ~/mini_golf/scripts/play.py --max-strokes 8
```

It checks localization before every stroke. If the check fails, it asks for
the 2D Pose Estimate again (`HELP NEEDED: not localized ...`): set it in RViz,
then press Enter. Play 2–3 games:
- move the pin between games (`set_target.py --once` again);
- put the ball somewhere new;
- keep the robot where it is (no restart: the map frame doesn't move).

Fill in the same sheet rows as step 3.

### Step 6. Copy the data (10 min)

```bash
mkdir -p ~/mini_golf/output/sessions/ros_log
find ~/.ros/log -mindepth 1 -maxdepth 1 -newermt "$(date +%F)" -exec cp -r {} ~/mini_golf/output/sessions/ros_log/ \;
cp ~/mini_golf/config/course.yaml ~/mini_golf/output/sessions/
tar czf ~/r4_output_$(date +%Y%m%d).tgz -C ~/mini_golf output
```

Then stow and shut down. Put `config/course.yaml` back to `use_map: false` if
you like (or leave it: the next session's guide says what to set). Commit the
tarball on a branch `r4-results`, as for R2 and R3, with the filled-in sheet
(section 4) in a text file next to it.

---

## 3. If something goes wrong

- **The base drives towards the ball, or the club comes down near something:**
  run-stop. Write down what it was doing (driving, small moves, the swing) and
  where the ball was.
- **It stops with `Not driving: N ball-like things in view`:** something else
  white is on the floor. Take it away, then run again.
- **No ball found at the start:** the ball must be in view from where the
  robot is, roughly ahead-right. Or give `--ball X Y` (within 40 cm).
- **A HIT that wasn't one:** carry on, but tick it on the sheet. It's the
  most important thing to fix.
- **Ctrl-C** is fine at any point. The run's folder keeps everything up to
  then, and the Ctrl-C itself is noted in `game.json`.

---

## 4. The sheet: what only you can see

Write these down by hand. Positions are from the tape cross in the test room;
on the course, just "how far from the pin" and which side.

**Step 1**

| # | What | Value |
|---|---|---|
| 1 | Hit check: was any roll judged HIT that didn't touch? Which (1–6)? | |
| 2 | Search: where you put the ball (A, B); did the robot touch the box? | / |

**Step 2: single strokes**

| # | Stroke | Ball start (tape) | Ball stopped (tape) | Really touched the pin? | Base or club touched anything? | Notes |
|---|---|---|---|---|---|---|
| 3 | A dry run | | — | — | | arm tucked while looking? |
| 4 | B 1 | | | | | |
| 5 | B 2 | | | | | |
| 6 | B 3 | | | | | |
| 7 | C lay-up | | | | | |
| 8 | D box | | | | | |
| 9 | E wall 5 cm | | — | — | | |
| 10 | E wall 40 cm | | | | | which way it played |

**Steps 3 and 5: games.** For each stroke: where the ball stopped (tape, if
you could) and whether a HIT really touched. Anything you did that it didn't
ask for (moved the ball, run-stop) also goes here.

| # | Game | Where | Strokes | Every stroke: stopped at / touched? | Help asked: what, what you did | Notes |
|---|---|---|---|---|---|---|
| 11 | 1 | test room | | | | |
| 12 | 2 | test room | | | | |
| 13 | 3 | test room | | | | |
| 14 | 4 | course | | | | |
| 15 | 5 | course | | | | |
| 16 | 6 | course | | | | |

**Other**

| # | What | Value |
|---|---|---|
| 17 | Course: did the wrong pose fail the check (step 4.4)? How many tries to localize? | / |
| 18 | Anything odd it did (drove somewhere strange, swung at nothing, missed the ball completely) | |

---

## What gets saved

**Every run's folder,** `output/games/<date>_<time>_<kind>/`: `stroke`,
`game`, `hit_check`, `search`, `localization`, `target`. Everything is written
as it goes, so a Ctrl-C or a crash keeps everything up to then.

| File | What |
|---|---|
| `game.json` | See below |
| `log.txt` | Every log line the terminal showed (including every prompt and what was typed), with the time since the start |
| `trace.csv` | The robot's pose (world frame and odom), the driver's mode and the lift, arm, wrist and head joints, 5 times a second |
| `NN_*.png` | Pictures: the pin, the ball and the other ball-like things, every look of the approach, the plan on the obstacle map, the stance |
| `NN_obstacles.npz` | The obstacle map each stroke planned on |
| `NN_preswing_lidar.json` | The lidar scan the pre-swing check used |
| `NN_obstacles_replanK.npz`, `NN_plan_replanK.png`, `NN_preswing_lidar_replanK.json` | After the pre-swing check found something in the swing arc: the map with the lidar's view from there added, the new plan, and the next pre-swing check's scan (K = 1, 2) |

`game.json` holds:
- the arguments;
- the settings: the course, club and calibration files as they were, and the
  git commit and changed files;
- per stroke:
  - the pin and the ball;
  - the plan's top shots;
  - the drive and the re-measure;
  - every look of the approach;
  - the swing (the measured speed);
  - the track;
  - the judgement;
- every help request and its answer;
- every localization check (course);
- the result;
- any Ctrl-C or error, with the traceback.

**The rest of the session, in `output/sessions/`:**
- `pytest.txt`: the test results;
- `t1_*.log`, `t2_*.log`: the navigation and camera launches, including
  Nav2's and AMCL's messages;
- `ros_log/`: ROS's own logs from today;
- `course.yaml`: as it was at the end.
