# R5: one hour on the robot, full games in the test room

R5 is the first time the robot plays whole games (`play.py`): strokes until
the ball touches the pin, asking you when it needs help. R4 only ran single
strokes. Since R4:
- the tracker ignores tape and other small white things;
- it starts following the ball at impact (R4 started ~2 s late);
- the ball is measured with the head pointed at it before planning;
- the camera's depth image can no longer be picked wrongly at startup;
- the terminal is quiet.

All of it passes the offline tests and the simulator; **none of it has run on
the robot.** `PLAN.md` section 8 has R4's results.

| # | What | Time |
|---|---|---|
| 0 | Setup | 10 min |
| 1 | Game 1: the open floor, with a check of the new log lines | 10 min |
| 2 | Game 2: tape on the floor | 10 min |
| 3 | Game 3: a far pin (2+ strokes) | 10 min |
| 4 | Game 4: a box between ball and pin | 10 min |
| 5 | Copy the data | 5 min |

That leaves ~5 min spare. If a game goes wrong, **note what you saw and go on
to the next one**: the games don't depend on each other. R6 (the course)
comes next.

**You don't need to copy anything from the terminal.** Everything is saved to
files, and the tarball in step 5 is all that's needed:
- every game's folder in `output/games/`;
- every script's full log in `output/logs/`;
- T1's and T2's output in `output/sessions/`.

What gets saved is listed at the end. Only what you **see** has to be written
down, on the sheet in section 4: whether a HIT really touched the pin, where
the ball really stopped, anything odd the robot did.

**Don't run the simulator (`sim_run.py`) on the robot's computer during the
session.** Its runs land in the same `output/games/` and get mixed up with the
robot's (half of R4's tarball was simulator runs).

---

## 1. Before the session (any computer, 5 min)

```bash
source ~/ament_ws/install/setup.bash
cd ~/mini_golf && git checkout golf-planning && git pull
python3 -m pytest -q -p no:anyio -k "not sim"      # ~25 s; all must pass
```

**Bring:**
- the club, 2 balls, the pin;
- the tall box (taller than 17 cm);
- masking tape, and **3–4 pieces of white tape or paper (~4 cm)** for game 2;
- a tape measure;
- this sheet.

---

## 2. On the robot

Positions are in **odom**, measured from a **tape cross**: x forward, y left,
in metres. Put a cross on the floor under the middle of the base, with a line
for its heading. Odom starts where the driver starts, so **put the robot back
on the cross and restart T1 before every game.**

### Step 0. Setup (10 min)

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
6. **T2 (camera)**, logged. Start it **before** anything in T3, and leave it
   running all session:
   ```bash
   PYTHONUNBUFFERED=1 ros2 launch stretch_core d435i_low_resolution.launch.py 2>&1 | tee ~/mini_golf/output/sessions/t2_$(date +%H%M%S).log
   ```
7. **T3:** `python3 ~/mini_golf/scripts/give_club.py`. The club goes in the
   gripper and the arm tucks.
8. Clear 3.5 m in front of the robot of anything white other than the ball and
   the pin (until game 2). Keep 1.5 m clear on its right (the club swings there).

All the commands below run in **T3**. To restart T1, press Ctrl-C in T1 and run
the same command again (it writes a new log file; that's fine).

**During a game**, the terminal shows each step and the prompts:
- `HELP NEEDED: ...`: do what it says, then press Enter (or type `s` and Enter
  to end the game).
- `Did the ball touch the pin? ... Type y or n`: answer what really happened.
- `N ball-like things in view (1: (x, y), 2: (x, y), ...). Type the number of
  the ball`: the positions are in metres from the tape cross (x ahead, y left).
  Type the ball's number. It ignores the others from then on.

**Don't touch the ball during a game unless it asks.** Every prompt and answer
is saved.

### Step 1. Game 1: the open floor (10 min)

The pin at **(2.5, 0.0)**, the ball at about **(1.5, −0.7)** (tape both spots).
The robot on the cross (restart T1).
```bash
python3 ~/mini_golf/scripts/play.py --target 2.5 0.0 --max-strokes 6
```

**Check these lines while it plays** (tick them on the sheet):
1. At the start: `detection: depth from /camera/aligned_depth_to_color/image_raw`.
   **If it says `depth/image_rect_raw`** or `is not published`, press Ctrl-C,
   restart T2, wait 10 s, and run the game again: positions would be 10–40 cm off.
2. `Ball measured with the head on it: (...)`. It only shows if the far look
   was off by more than 2 cm (likely, as in R4).
3. After the swing: `track: stopped after N s, M sightings ...`, with M well
   above R4's 1–6 and N a few seconds, not 30.
4. The terminal stays readable: no `robot_to_odom_mat` matrices and no
   `move_to_pose:` lines.

The game ends `Game over: HIT after N stroke(s)` (or `STOPPED` / `MAX STROKES`
and why). If it judges HIT, note whether it really touched.

### Step 2. Game 2: tape on the floor (10 min)

The same layout, plus 3–4 pieces of white tape or paper:
- one ~60 cm beyond the pin, at about **(3.1, 0.5)**;
- one beside the robot's path, at about **(1.1, 0.4)**;
- one or two more anywhere in view, but not within 30 cm of the ball or the pin.

Tape where you put them. The robot on the cross (restart T1).
```bash
python3 ~/mini_golf/scripts/play.py --target 2.5 0.0 --max-strokes 6
```
- It should **ask which is the ball** (`N ball-like things in view ...`): type
  the ball's number.
- `decoys: ignoring from now on (...)`: the tape's positions. They may appear
  again later in the game, as it sees more of them.
- After a stroke, the ball's rest (`track: ... rest (x, y)`) and the next
  stroke's search must go to the **ball**, never a piece of tape. If one does,
  note which (the sheet).

**Take the tape away** after this game.

### Step 3. Game 3: a far pin (10 min)

The pin at **(3.5, 0.5)**, the ball at about **(1.0, −0.5)**. The longest roll
is ~1.8 m, so this takes at least 2 strokes. The robot on the cross (restart T1).
```bash
python3 ~/mini_golf/scripts/play.py --target 3.5 0.5 --max-strokes 6 --driver nav2
```
Between strokes it finds the ball from where the last stroke went, drives
there with Nav2 and plays again. Note how many strokes it took, and every help
request (what it said, what you did).

### Step 4. Game 4: a box between ball and pin (10 min)

The ball at about **(1.0, −0.6)**, the pin at **(3.0, −0.6)**, the tall box at
**(2.0, −0.6)** between them. The robot on the cross (restart T1).
```bash
python3 ~/mini_golf/scripts/play.py --target 3.0 -0.6 --max-strokes 6 --driver nav2
```
It should play round the box (not into it). If the pre-swing check finds the
box in the swing arc, it says so, tucks the club and plans again (`re-plan 1 of
2`). If it says the ball is stuck and asks, move the ball ~40 cm away from
the box and press Enter.

**If there is time:** one more game with a layout of your choice. Write the pin,
ball and any box positions on the sheet.

### Step 5. Copy the data (5 min)

```bash
mkdir -p ~/mini_golf/output/sessions/ros_log
find ~/.ros/log -mindepth 1 -maxdepth 1 -newermt "$(date +%F)" -exec cp -r {} ~/mini_golf/output/sessions/ros_log/ \;
cp ~/mini_golf/config/course.yaml ~/mini_golf/output/sessions/
tar czf ~/r5_output_$(date +%Y%m%d).tgz -C ~/mini_golf output
```

Then stow and shut down. Commit the tarball on a branch `r5-results`, with the
filled-in sheet (section 4) in a text file next to it.

---

## 3. If something goes wrong

- **The base drives towards the ball, or the club comes down near something:**
  run-stop. Write down what it was doing and where the ball was.
- **It drives to a piece of tape, or tracks it:** let the stroke finish (or
  Ctrl-C if it's about to hit something), and note which piece.
- **A HIT that wasn't one:** carry on, but write it down. It's the most
  important thing to fix.
- **It stops with `N ball-like things in view` and doesn't ask:** you ran it
  with `--no-ask`. Run without it.
- **Ctrl-C** is fine at any point. The game's folder keeps everything up to
  then, and the Ctrl-C is noted in `game.json`.

---

## 4. The sheet: what only you can see

**Game 1: the new log lines**

| # | What | Value |
|---|---|---|
| 1 | `depth from /camera/aligned_depth_to_color/image_raw`? | |
| 2 | `Ball measured with the head on it` seen? | |
| 3 | `track: ... M sightings` (M) and the time (N s), first stroke | / |
| 4 | Terminal readable (no matrices, no `move_to_pose:`)? | |

**Every game.** For each stroke: where the ball really stopped (tape, if you
can do it without touching it), and for a HIT, whether it really touched. Also
anything you did that it didn't ask for (moved the ball, run-stop).

| # | Game | Strokes | Each stroke: stopped at / touched? | Help asked: what, what you did | Result (HIT / STOPPED / MAX) | Notes |
|---|---|---|---|---|---|---|
| 5 | 1 open | | | | | |
| 6 | 2 tape | | | | | asked which is the ball? tracked a piece of tape? |
| 7 | 3 far | | | | | |
| 8 | 4 box | | | | | played round it? re-planned? |
| 9 | 5 (your layout) | | | | | layout: |

**Other**

| # | What | Value |
|---|---|---|
| 10 | Where you put the tape in game 2 | |
| 11 | Anything odd it did (drove somewhere strange, swung at nothing, missed the ball) | |

---

## What gets saved

**Each game's folder,** `output/games/<date>_<time>_game/`, written as it goes
(a Ctrl-C or a crash keeps everything up to then):

| File | What |
|---|---|
| `game.json` | See below |
| `log.txt` | Every log line, including those the terminal no longer shows (every head and arm move, every blob the camera looked at) and every prompt and answer, with the time since the start |
| `trace.csv` | The robot's pose (odom), the driver's mode and the lift, arm, wrist and head joints, 5 times a second |
| `NN_*.png` | Pictures: the pin, the ball and the other ball-like things, every look of the approach, the plan on the obstacle map, after the shot |
| `NN_obstacles.npz`, `NN_obstacles_replanK.npz` | The obstacle map each stroke planned on (and after a re-plan) |
| `NN_preswing_lidar*.json` | The lidar scan of each pre-swing check |

`game.json` holds:
- the arguments, the settings, the config files and the git commit;
- per stroke:
  - the pin;
  - the ball (the first look and the one with the head on it);
  - the plan's top shots;
  - the drive and the re-measure;
  - every look of the approach;
  - the swing;
  - the track;
  - the judgement;
  - the decoys learned;
- every help request and its answer;
- the result.

**The rest:**
- `output/logs/<time>_<script>.log`: every script's full log (`give_club.py`
  too);
- `output/sessions/`: `pytest.txt`, `t1_*.log` and `t2_*.log` (the navigation
  and camera launches), `ros_log/` (ROS's own logs from today), and
  `course.yaml` as it was at the end.
