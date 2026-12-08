# R3: one hour on the robot

**Ran on 2026-12-07.** The results are in `PLAN.md` section 8 ("R3
results"); what it didn't reach moved to `R4_Testing.md`. This file is kept as
the record of what R3 was.

R3 is short (one hour), so it only tests what matters most for R4's full
strokes, in priority order. Everything here is built and passes the offline
tests and the simulator; none of it has worked on the robot yet. `PLAN.md`
section 8 has R2's results; `R2_Testing.md` has the longer descriptions of
each script (the sections referred to as "R2 3.x").

What R3 is for, most important first:

1. **The approach, fixed after R2** (`run_approach.py`): R2's 3.7 failed (it
   chased white things that weren't the ball and once drove over it). Every
   stroke in R4 starts with it.
2. **The robot-body mask with the club in view** (`debug_body.png`): not seen
   in R2.
3. **The hit check** (`run_hit_check.py`): every stroke ends with it.
4. **One real shot after lining up** (`run_approach.py --swing`): a first look
   at where the ball goes with the new club's bias (12.2°).
5. **The search** (`run_search.py`), if there is time.

If something fails, **move on**: there's no time to debug on the robot. Steps
2, 3 and 5 don't depend on step 1. **You don't need to copy the terminal:**
`run_approach.py`, `run_hit_check.py` and `run_search.py` save everything needed
to work out afterwards what happened in their folder in `output/games/` (see
"What gets saved" below); the tarball in step 6 is all that's needed. Notes on
what you *saw* (the robot touched the ball, drove somewhere odd, the tape
numbers) still help: write them in section 4.

---

## 1. Before the session (10 min, any computer)

```bash
source ~/ament_ws/install/setup.bash
cd ~/mini_golf && git checkout golf-planning && git pull
python3 -m pytest -q -p no:anyio -k "not sim"      # ~5 s; all must pass
```

If there's time, the simulator runs of what R3 tests (each should end `sim: exit
code 0` with the line shown):

```bash
python3 scripts/sim_run.py --speed 5 --scenario approach_pin run_approach.py --target 2.5 0.0 --check   # Lined up in N looks ... pre-swing check: ok
python3 scripts/sim_run.py --speed 5 --scenario approach_r2 run_approach.py --target 2.5 0.0           # Not driving: 2 ball-like things in view
python3 scripts/sim_run.py --speed 5 --scenario approach_r2 run_approach.py --target 2.5 0.0 --ball 1.5 -1.0 --check   # Ball checked: at (1.50, -0.70) ... Lined up
python3 scripts/sim_run.py --speed 3 --scenario hit_check run_hit_check.py --pin 2.0 0.0 --rolls 4 --no-ask           # Hit check: 4 right, 0 wrong
```

Bring: the club, 2 balls, the pin, a tape measure, masking tape, one box taller
than 17 cm (60 cm tall for the search), a small white paper scrap (~4 cm), and
this sheet (section 4) to fill in.

---

## 2. On the robot (one hour)

Run everything in **T3** (and **T4** where it says so). Positions are in odom,
measured from the tape cross (x forward, y left).

### Step 0. Setup (10 min)

1. `stretch_free_robot_process.py`, `stretch_robot_home.py`, `stretch_robot_stow.py`;
   `cd ~/mini_golf && git checkout golf-planning && git pull`.
2. `config/course.yaml`: `use_map: false`, `test_room_driver: odom_drive`.
3. **The robot on the tape cross** (put one down first: a cross under the
   middle of the base and a line for its heading). Odom starts where the driver
   starts, so restart T1 with the robot on the cross whenever you move it back.
4. **T1:** `ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py use_map:=false`
   (`use_rviz:=false` over SSH). **T2:** `ros2 launch stretch_core d435i_low_resolution.launch.py`.
5. `python3 ~/mini_golf/scripts/give_club.py` (club in the gripper; it tucks).
6. Clear the floor in front of the robot (3 m) of **anything white** other than
   the ball and the pin. Keep 1.5 m clear on the robot's right (the club).

### Step 1. The robot-body mask with the club in view (5 min)

```bash
python3 ~/mini_golf/scripts/run_swing.py --stop-before-downswing     # T3: the club lowers and waits
python3 ~/mini_golf/scripts/run_detection.py --frame base_link --n 5  # T4, while T3 waits    
```
- Open `output/debug/debug_body.png`: the red tint must cover the arm, the
  wrist (with its white marker) and the club, and not the floor beside them.
  If the club isn't in the picture, run `run_look_at.py 0.2 -0.7` in T4 and
  then `run_detection.py --frame base_link --n 5 --keep-head` (so the head
  stays where `run_look_at.py` pointed it).
- No `find_ball -> (...)` on the robot (with no ball out).
- Press Enter in T3: the club rises and tucks.

### Step 2. The approach (25 min)

The pin at the target (2.5, 0.0); the ball at about **(1.5, −0.7)** (tape it).
Nothing else white on the floor.

**A. Found by the camera, with `--show` and `--check`:**
```bash
python3 ~/mini_golf/scripts/run_approach.py --target 2.5 0.0 --show --check
```
Expect, in order:
1. `Pin at (2.5x, 0.0x) in odom (from camera+lidar)`.
2. The ball found; `Ball (1.5x, -0.7x), target (2.50, 0.00) ...; shot pose (...)`.
3. `Stance: ok (...)`.
4. `staging: driving to (...)`: the robot drives with the club tucked. **It must
   not touch the ball.**
5. `approach 1, 2, ...: ball (...) in base_link, ... : rotate / extend /
   translate ...`. After the last translate the ball may be under the tucked
   arm (masked red in `01_lookNN.png`): then `approach N: the ball is hidden by
   the robot's body; using where odometry puts it, (...) (... cm moved since it
   was last seen)` and the looks go on with that (fixed 2026-12-07: it used to
   stop here with `no ball within 15 cm`). Then `approach: blind move 20.0 cm forward, odometry says ...`,
   then `Lined up in N looks: heading ..., ball ... cm along / ... cm to the side
   ..., extension E m, ...`.
6. `pre-swing check: ok`.
7. `--show`: the club lowers at the robot's back, then turns slowly to 6 cm
   behind the ball. **Tape:** the gap between the face and the ball (expect ~6
   cm) and how far the face's middle is from the ball's middle sideways (expect
   under 1–2 cm). Press Enter: it rises and tucks.

If it stops with `the ball isn't where it should be`, `the ball is hidden by the
robot's body and the base has moved ...`, `driving there would bring
the base too close to the ball`, `... more than 0.8 m from where the approach
started`, or `Not driving: ...`, write down the line: the fixes made it stop
instead of chasing. Then go on to C.

**B. Another angle** (if A worked): put the robot back on the cross (restart
T1), the ball at about **(1.3, 0.4)** (front-left), and run A's command again.
Tape the same.

**C. A rough `--ball`:** the ball back at about (1.5, −0.7), robot on the
cross:
```bash
python3 ~/mini_golf/scripts/run_approach.py --target 2.5 0.0 --ball 1.5 -0.9
```
Expect `Ball checked: at (1.5x, -0.7x), ~20 cm from --ball`, and it lines up on
the real ball (not on (1.5, −0.9)). Stop it after `Lined up` (it tucks).

**D. A white scrap near the ball:** put the paper scrap ~50 cm from the ball,
robot on the cross:
```bash
python3 ~/mini_golf/scripts/run_approach.py --target 2.5 0.0
```
Expect `Not driving: 2 ball-like things in view: (...), (...)`. The robot doesn't
move. **Take the scrap away.**

### Step 3. The hit check (10 min)

The pin at **(2.0, 0.0)**, robot on the cross (it doesn't drive):
```bash
python3 ~/mini_golf/scripts/run_hit_check.py --pin 2.0 0.0 --rolls 6
```
For each roll: put the ball ~1 m short of the pin when asked; at `Tracking: roll
the ball now` roll it **into the pin**, **just past it** (~5 cm from its edge)
or **well past it**, two of each. It logs `hit check: HIT / MISS / UNSURE:
<reason>`; type what really happened (`y` / `n`). Note the last line: `Hit
check: N right, M wrong (K false hits), U unsure`. **A false hit is the one that
matters.**

### Step 4. One real shot (5 min, if step 2 lined up)

The pin back at (2.5, 0.0), the ball at about (1.5, −0.7), robot on the cross,
the area clear:
```bash
python3 ~/mini_golf/scripts/run_approach.py --target 2.5 0.0 --check --swing 1.5
```
It lines up, runs the pre-swing check, swings at 1.5 rad/s (about 1.4 m: the
pin is 1.2 m away), and tucks. **Tape where the ball stopped**, and note whether
it went left or right of the pin and by how much. That checks the 12.2° bias
and the distance table in one shot. (No tracking or hit check yet: that's G4.)

### Step 5. The search (5 min, if time)

Robot on the cross, the tall box at (2.3, 0.0):
```bash
python3 ~/mini_golf/scripts/run_search.py --hint 2.0 -0.5           # the ball near (2.0, -0.5): how: hint
python3 ~/mini_golf/scripts/run_search.py --hint 3.0 0.0 --spread 0.15   # the ball at (3.0, 0.0), behind the box: how: viewpoint
```

### Step 6. Copy the data (5 min)

```bash
tar czf ~/r3_output_$(date +%Y%m%d).tgz -C ~/mini_golf output
```
Then stow and shut down. Commit the tarball on a branch `r3-results`, as for R2.

**What gets saved** (each run's folder `output/games/<date>_<time>_<kind>/`, all
written as it goes, so a Ctrl-C or a crash keeps everything up to then):

| File | What |
|---|---|
| `game.json` | the arguments, every step's data and events, the result; a Ctrl-C or error as an `exception` event with the traceback |
| `log.txt` | every log line the terminal showed, with the time since the start |
| `trace.csv` | the robot's pose (odom), the driver's mode and the lift, arm, wrist and head joints, 5 times a second for the whole run |
| `01_pin.png`, `01_start.png` | (approach) what the camera saw when finding the pin and the ball: the chosen ball (green), other ball-like things (red, with their positions), `--ball` (yellow), the pin (blue), the robot's masked body (red tint) |
| `01_lookNN.png` | (approach) the same for every look of the precise approach; each look's numbers (every candidate, the chosen ball, the expected position, the head, the correction) are `look` events in `game.json` |
| `01_stance.png`, `obstacles.npz` | (approach) the obstacle map with the robot, the ball, the shot, pre-impact and staging poses and the target |
| `01_preswing_lidar.json` | (approach `--check`) the lidar scan the pre-swing check used |
| `01_swing_check_lidar.json` | (approach `--swing`) the lidar scan of the check with the club lowered, just before the downswing, its problems and the joints |

---

## 3. If something goes wrong

- **The approach drives towards something that isn't the ball:** press Ctrl-C.
  Note what it was (where, what colour), and the `approach N:` lines.
- **The robot gets close to the ball during the drive:** run-stop. Note where
  the ball and the robot were, and whether it was the drive (`staging: ...`) or
  the small moves (`approach N: ...`).
- **No ball found at the start:** the ball must be in the camera's view from
  the cross, roughly ahead-right; or give `--ball` (it only needs to be within
  40 cm).
- Every run is logged in `output/games/` with every look and move, the log,
  the trace and the pictures (see "What gets saved"), so a failure can be pieced
  together later from the tarball.

---

## 4. The numbers R3 should fill in

| # | What | Step | Value |
|---|---|---|---|
| 1 | `debug_body.png`: arm, wrist, club covered; floor beside them not? Any false ball on the robot? | 1 | |
| 2 | A: lined up? Looks; the logged heading / along / side errors; extension | 2 A | |
| 3 | A `--show` tape: face-to-ball gap (cm), sideways offset (cm) | 2 A | / |
| 4 | Did the base touch the ball (drive or small moves)? | 2 | |
| 5 | B (front-left): lined up? Tape gap / offset | 2 B | / |
| 6 | C: `Ball checked` at (...), lined up on the real ball? | 2 C | |
| 7 | D: stopped with "2 ball-like things"? | 2 D | |
| 8 | Any stop message from the new checks (copy it) | 2 | |
| 9 | Hit check: right / wrong / false hits / unsure, of 6 | 3 | / / / |
| 10 | The shot at 1.5 rad/s: where it stopped (x, y), how far left/right of the pin | 4 | |
| 11 | Search: how found, near / behind the box | 5 | / |
| 12 | Anything that failed, with the command and log | all | |
