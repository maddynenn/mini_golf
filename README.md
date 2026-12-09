# mini_golf

A Stretch 3 robot (Hello Robot, ROS 2 Humble) that plays mini golf on its own.
It holds a putter in its gripper and swings it with its wrist. It finds the
golf ball with its head camera, chooses a shot, drives to where it has to
stand, lines up, swings, follows the ball with its head and judges whether it
touched the target. Then it does it all again from wherever the ball stopped,
until the ball touches the target.

**The game.** The target is a white bowling pin standing on the floor. The
ball has to touch it: a direct hit or a graze both count. Usually the pin is
further away than one stroke can roll (about 1.8–2.3 m at most), or there's
something in the way, so a game takes several strokes: lay-ups that bring the
ball closer, then a putt at the pin. The robot may not touch the ball with
anything but the club.

**Status.** In robot session R6 (2026-12-08) the robot played a game on its
own on an open test-room floor: a lay-up from 2.6 m that stopped 40 cm from the
pin, a short shot, then a putt that hit it (`Game over: HIT after 3
stroke(s)`). Games round an obstacle work in the simulator and haven't been
run on the robot yet. [PLAN.md](PLAN.md) has the plan, the status of every part
and the results of every robot session.

Commands assume the repo is at `~/mini_golf` on the robot's computer. The step
by step guide to playing a game is section 2.

---

## 1. How it works

### 1.1 The robot and its parts

- **The club** is held in the gripper at the end of the telescoping arm. The
  arm is lowered until the club head is just above the floor. The **wrist yaw**
  joint swings it side to side through the ball, on the robot's **right**
  side. How fast the wrist turns decides how far the ball rolls.
- **The head camera** (an Intel RealSense D435i on a pan-tilt head, 1.3 m up)
  finds the ball, the pin and anything else white, in colour and depth.
- **The lidar** on the base, 17 cm up, sees walls, boxes and the pin, but not
  the ball (it's lower than the lidar).
- **The base** drives with wheel odometry, or with Nav2 path planning.

Everything is in one world frame:
- **Test room:** `odom`, which starts where the robot is when the navigation
  launch starts: x forward, y left, in metres.
- **The WVH course:** `map`, a saved map the robot localizes on with AMCL.

`config/course.yaml` picks the mode (`use_map`).

### 1.2 A game

`scripts/play.py` runs `game/play.py`, which plays strokes until the ball
touches the pin. After each stroke (`game/play.py`, `next_step`):

| The stroke ended | Next |
|---|---|
| HIT | The game is over |
| MISS, or UNSURE (the person said it didn't touch) | The next stroke, starting where the track says the ball went |
| The ball was "stuck" (no stance had room) | It doesn't happen any more: the stroke plays a forced shot instead (below) |
| The ball wasn't found | Ask the person to put it where the robot can see it |
| Failed (a drive, the approach or the pre-swing check) | Try again from where the ball is; stop after 3 failures in a row |

On the real course, localization is checked before every stroke. If it's
lost, the person is asked to set the pose in RViz again.

### 1.3 One stroke, step by step

`game/stroke.py`, `play_stroke`:

1. **The pin.** The robot looks at where the pin should be, and finds it with
   the camera and the lidar (`perception/target_detector.py`). Its position is
   measured again at every stroke, so odometry drift doesn't build up. The pin's
   white pixels are cut out of every later ball detection.
2. **The ball.**
   - **First stroke:** the one ball-like thing in view. With several, it asks
     which one is the ball. Or the one near a rough `--ball X Y`.
   - **Later strokes:** a search from where the last track says the ball went
     (section 1.5).

   Then the head points straight at the ball and measures it again: off-centre
   in the picture, positions are several centimetres out.
3. **The shot** (section 1.4): the best direction and wrist speed, from the
   obstacle map.
4. **The drive** (section 1.5) to the **staging pose**, 0.5 m behind where the
   robot will stand, with the club tucked (high and inside). If it can't get
   there, it tries the next-best shot.
5. **The re-measure.** From staging (about 1 m from the ball) the ball is
   measured again, and the shot is re-aimed from that more accurate position.
   If the ball moved more than 25 cm, or the re-aimed stance is blocked, the
   shot is planned again.
6. **The precise approach** (`navigation/approach.py`): small moves in
   position mode, re-measuring the ball after each, until the ball is exactly
   20 cm in front of the club head, then a 20 cm "blind" move forward (the
   robot's body hides the impact spot from the camera).
7. **The pre-swing check** (`game/preswing.py`), with the club lowered:
   - the ball is still where it was (2 cm);
   - the blind move went as far as asked (1 cm);
   - the lidar sees nothing in the club's swept arc.

   If something is in the arc, the club tucks, the lidar's view from there is
   added to the map, and the shot is planned again (at most twice).
8. **The swing** (section 1.6). Just before the downswing the head turns to
   look along the shot.
9. **Tracking.** The moment the club passes the ball, the head camera starts
   following the ball (`perception/tracker.py`) until it stops, is lost, or
   30 s pass.
10. **The judgement** (`game/hit.py`, section 1.3.1). If it can't tell, it asks
    the person (y/n).

#### 1.3.1 Seeing and judging

- **The ball** (`perception/ball_detector.py`): white, round, ball-sized blobs
  in the colour image. Each one is placed in 3D with the aligned depth image,
  and only kept if it's on the floor.
  - **The robot's own body** (arm, gripper, club, the white markers on the
    wrist) is masked out using its joint angles. Without that, R1 took a wrist
    marker for the ball.
  - **The pin** is masked out too, using its profile.
- **Decoys** (`perception/decoys.py`): tape and other small white things on the
  floor look like a ball. Anything ball-like seen while the real ball is known
  is remembered for the rest of the game and ignored from then on:
  - at the start of a stroke;
  - in a look along the shot just before the downswing.
- **Tracking:** a Kalman filter on the ball's detections.
  - **How much each detection is trusted:** less when the head is turning
    (the picture blurs).
  - **What's rejected:** anything further than the shot could roll, and jumps
    the filter can't explain.
  - **When it ends:** "stopped" when 3 detections over 1 s agree within 3 cm;
    "lost" when it hasn't been seen for longer than it would take to stop.
- **The judgement:**
  - **HIT:** the ball's smoothed path passes within touching distance of the
    pin (its radius at ball height + the ball's + 1 cm); or it turns sharply
    (more than 35°) right by the pin; or it vanished right by the pin while
    heading into it.
  - **MISS:** it was seen at rest well away from the pin.
  - **UNSURE:** anything else. Then the robot asks.

  A false HIT is the worst mistake, so the rules lean towards UNSURE.

### 1.4 Planning the shot: directions, speeds and stances

`game/shot_planner.py`, `plan_shot`, pure logic (`scripts/plan_shot.py` runs it
offline). It takes:
- **the obstacle map:** the course map's walls plus what the lidar has seen,
  as a 5 cm grid (`world/obstacles.py`);
- **the ball and the pin;**
- **the swing calibration** (`game/shot_model.py`, section 1.7).

**Directions and stances.** Every 5° round the ball, plus the direct line to
the pin, is a possible direction. A direction is only kept if:
- **the ball can roll freely** at least 30 cm that way;
- **there's a stance for it** (`game/feasibility.py`, `stance`):
  - **The shot pose:** where the robot must stand so the club head is on the
    ball at impact. The robot faces the shot direction *minus* the swing's
    bias: the ball doesn't leave straight ahead, it goes about 12° left of the
    robot's heading. So the robot stands facing a little to the right of where
    the ball should go (`game/shot.py`, `shot_pose_for`).
  - **Room for the base** at three poses: the shot pose, the pre-impact pose
    (20 cm back) and the staging pose (50 cm back). Each needs the robot's
    radius plus 5 cm, and a clear straight line between staging and the shot
    pose.
  - **Nothing in the club's swept arc:** from the backswing round through the
    follow-through (+15°), out to the club's reach plus half the 27 cm putter
    head plus 10 cm. The pin itself is left out of this check (16 cm round it),
    or no shot within ~0.6 m of the pin could be aimed at it.

**Speeds.** For each direction:
- six speeds across the calibrated range (0.6–2.5 rad/s);
- on the direct line, also the speed that rolls 40 cm past the pin.

**Scoring.** Each (direction, speed) is simulated with 16 noisy launches. The
noise is the calibration's spread in distance and direction. Each roll goes
through `game/ball_model.py`: constant deceleration, bounces off walls and
obstacles keeping 60% of the speed, the pin as the target. The score is:
- **P(hit) × 6 m**, plus
- **the misses' average value:** minus their distance to the pin *by ball
  path* (round obstacles, not as the crow flies), minus 1 m if a miss ends
  within 15 cm of an obstacle, minus 10 m if the pin can't be reached from
  there.

So a shot that can't score is still worth playing if it leaves the ball close.
That's a lay-up, and lay-ups round obstacles come out of the same search.

**Refining.** The 4 best are refined (±4° in 1° steps, three speeds, 48
launches each). The best 5 (at least 6° apart) are kept as fallbacks. A plan
takes under a second.

**Stuck balls.** If no direction has a stance (for example, the ball against a
wall), the planner plays anyway: the best shot among the stances without room
("forced shot"). The pre-swing check still stops the swing if something is
really in the club's way.

### 1.5 Planning paths and driving

**The drive to staging** (`game/shot.py`, `drive_to_staging`). The club is
always tucked first: every drive and base turn checks
(`navigation/drive_guard.py`).
- **Test room, `test_room_driver: odom_drive`** (the default;
  `navigation/odom_drive.py`): straight lines on wheel odometry. If the
  straight line passes the ball, it goes through a detour waypoint beside it,
  keeping the robot's centre 47 cm from the ball. It stops if the lidar sees
  something in the way.
- **Test room with Nav2** (`--driver nav2`), **and the real course:** Nav2
  plans the path (Regulated Pure Pursuit; `config/nav2_params.yaml`) round
  everything its costmaps see. The lidar can't see the ball, so it's published
  as an obstacle (`navigation/ball_obstacle.py`) for the drive. Use Nav2 when
  there's an obstacle to drive round.

**The obstacle map** (`world/obstacles.py`). Two layers:
- **static:** the course map's walls, never cleared;
- **seen:** lidar marks. A mark is cleared when a later beam passes through
  it, or after 2 minutes unseen, so a person walking past doesn't stay an
  obstacle.

Each stroke plans on a fresh map built from a couple of seconds of lidar. A
re-plan after the pre-swing check adds the lidar's view from where the robot
stands, since an obstacle's far side often can't be seen from the first spot.

**Finding the ball after a shot** (`perception/ball_search.py`), in order:
1. **Look near the hint:** where the track says it stopped, half way back
   along its path, and a ring round it.
2. **Drive to a viewing spot** if those places are hidden or too far
   (`navigation/viewpoint.py`). The spot is free for the base, reachable,
   1–2.5 m from the hint with a clear line of sight, and as short a drive as
   possible.
3. **Sweep the head:** right to left from 90° right, at three tilts. Then turn
   the base 90° and sweep again, up to a full circle.
4. **Ask the person.**

**The precise approach** (`navigation/approach.py`). Nav2 stops within about
15 cm and 14°; a putt needs about 1° and 1 cm. So, one move at a time,
re-measuring the ball each time:
1. **Turn** until the heading is the shot's (within 0.5°).
2. **Choose the arm extension** that puts the club head level with the ball out
   to the side (or sidestep if it's out of reach). The arm stays tucked while
   it looks, because an extended arm hides the ball.
3. **Drive straight** until the ball is 20 cm in front of the club head (within
   1 cm).

**Safety rules for these moves:**
- The base never gets closer than 45 cm to the ball.
- The moves may not take it more than 80 cm from where the approach started.
- A look only takes a ball near where it should be.
- When the last move brings the ball under the tucked arm, it's followed on
  odometry.

### 1.6 The swing

`manipulation/swing.py`, `swing`:
1. **Get ready.** From the tucked pose: extend the arm to the approach's
   extension, turn the club to the backswing side while still high, then lower
   it. The gripper tip ends 38.5 cm above the floor, with the club head about
   1.5 cm off it. The club never comes down where the ball is.
2. **The pre-swing check** (section 1.3, step 7). If it fails, the club rises
   and tucks without hitting.
3. **Aim the head** 1 m ahead along the shot, and look for decoys there.
4. **The downswing.** The wrist turns from the backswing (−1.57 rad) through
   straight out (0 rad, the impact) to the end of the follow-through (1.0 rad),
   at the planned speed. The wrist's real speed is measured from
   `/joint_states` and logged (`downswing: asked S rad/s; ... at impact I
   rad/s`). Tracking starts in a separate thread the moment the wrist passes
   the ball. The head only starts following once the wrist has stopped,
   because a head goal would cut the wrist's move short.
5. **Follow-through.** Raise the club and tuck it.

The arm never goes below the basket's limits (`manipulation/arm.py`). The club
is given to the robot with `give_club.py`: the claw opens for 3 s, closes on the
club, and the arm tucks.

### 1.7 What's measured and calibrated

| What | Where | How |
|---|---|---|
| Wrist speed → how far the ball rolls (a table: 0.6 rad/s ≈ 0.48 m … 2.0–2.5 rad/s ≈ 1.77 m), the direction bias (12.2° left) and its spread (±3.2°), the rolling deceleration | `config/swing_calibration.yaml` | `scripts/calibrate_swing.py`: the robot hits the ball at several speeds and tracks where each stops. R5 and R6's long shots rolled ~2.2 m, so a recalibration on the demo floor is worth doing |
| Where the club head is at impact, for each arm extension, and the face angle | `config/club.yaml` | `scripts/measure_club.py` |
| The pin's profile (height, widths) | `target_shape` in `config/course.yaml` | Measured by hand |
| Arm, gripper and club measurements | `src/mini_golf/robot_specs.py` | Measured by hand (R1, R2) |

The Monadnock robot needs wrist and claw offsets: set `MONADNOCK = True` in
`src/mini_golf/robot_specs.py` there. It's `False` for the original robot,
the one the demo uses.

### 1.8 Logs

Every run writes a folder in `output/games/<date>_<time>_<kind>/`, written as
it goes, so a crash or Ctrl-C keeps everything up to then:
- **`game.json`:** every stroke step by step: the pin, the ball, the plan's top
  shots, the drive, every look of the approach, the swing, the track, the
  judgement. Also every help request and answer, the settings and config
  files, the git commit, and the result.
- **`log.txt`:** every log line, including the routine ones the terminal no
  longer shows.
- **`trace.csv`:** the robot's pose and joints, 5 times a second.
- **Pictures and obstacle maps.**

Every script's full log also goes to `output/logs/`. `scripts/show_game.py`
summarises and draws a run.

---

## 2. Playing a game: the step-by-step guide (the demo)

This is how to set up and play a game from scratch. It's written for the test
room, which is the likely place for the demo. The real-course differences are
in 2.7.

### 2.1 What you need

- The robot (the original one, `MONADNOCK = False` in `robot_specs.py`),
  charged, on a clear floor of at least 4 × 3 m. Nothing white on the floor
  other than the ball and the pin: tape, paper and cups all look like a ball.
- The club, the ball, the pin.
- For a game round an obstacle: a box **taller than 17 cm** (the lidar must
  see it), 40–60 cm wide.
- Masking tape and a tape measure, for the start cross and the positions.
- Someone at the **run-stop** button the whole time.

### 2.2 Lay out the course

1. **The start cross.** Put a tape cross on the floor where the robot will
   start: one line for its heading. Positions are measured from it: **x
   forward, y left**, in metres.
2. **The robot on the cross,** facing along the heading line.
3. **The pin and the ball.** For a game of at least two strokes, put the pin
   further than one roll. The layouts that have worked:

| Game | Pin (`--target`) | Ball | Notes |
|---|---|---|---|
| Open floor | (3.5, 0.2) | about (1.0, −0.6) | 2.6 m: a lay-up, then a putt. R6's winning layout |
| Round an obstacle | (3.5, −0.6) | about (1.0, −0.6) | The box centred at (1.8, −0.6), on the line between them: the first stroke has to go round it. Use `--driver nav2` |

   - **The ball:** ahead and to the **right** of the robot, about 1 m out, where
     the camera sees it at the start. Its exact position doesn't matter: the
     robot finds it.
   - **The pin:** its position should be within ~30 cm. The robot finds it with
     the lidar from there.
4. **Keep clear:** 1.5 m clear on the robot's right (the club swings there),
   and nothing low that the lidar can't see.

### 2.3 Start the robot (once per session)

In every terminal, first:
```bash
source ~/ament_ws/install/setup.bash
```

Then:
```bash
stretch_free_robot_process.py     # free the hardware from any other process
stretch_robot_home.py             # home the joints (after every power-on)
stretch_robot_stow.py             # stow the arm
cd ~/mini_golf && git checkout main && git pull
```

Check `config/course.yaml`: `use_map: false` and `test_room_driver:
odom_drive`. The test room's driver can also be chosen per game with
`--driver`.

### 2.4 Start navigation and the camera

**T1, navigation** (leave it running):
```bash
ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py use_map:=false
```
- **What it starts:** the robot's driver, the lidar and Nav2 (in the odom
  frame).
- **Ready when:** `Managed nodes are active` appears (10–20 s).
- **Over SSH** without the robot's screen, add `use_rviz:=false`.
- **Don't also start `stretch_driver.launch.py`.**
- **Odom starts where the robot is when T1 starts.** So restart T1 (Ctrl-C,
  then the same command) **with the robot on the cross before every game.**

**T2, the head camera** (leave it running):
```bash
ros2 launch stretch_core d435i_low_resolution.launch.py
```

**Check both** in T3, pressing Ctrl-C after a few lines of each:
```bash
ros2 topic hz /scan_filtered            # lidar: about 7–10 Hz
ros2 topic hz /camera/color/image_raw   # camera: about 15 Hz
```

### 2.5 Give the robot the club

```bash
python3 ~/mini_golf/scripts/give_club.py
```
1. The arm rises and the gripper turns outward.
2. **The claw opens for 3 s:** put the club's grip in it, the way it has
   always been held.
3. It closes and tucks the club, high and inside.

The club must not slip in the gripper. If it does, run it again.

### 2.6 Play

The robot on the cross (T1 restarted), the pin and ball in place:
```bash
python3 ~/mini_golf/scripts/play.py --target 3.5 0.2 --max-strokes 6
```
For the obstacle game: `--target 3.5 -0.6 --max-strokes 6 --driver nav2`.

**What happens,** each stroke, in the terminal:
1. `Game: the pin at (...)`.
2. **The pin and the ball:** `Pin at (...) (from lidar)`, then the ball found
   (and `Ball measured with the head on it: ...` if the first look was more
   than 2 cm off).
3. **The plan:** `shot 1: +X deg (+Y from the pin), S rad/s: P(hit) N %, ...`.
   The first stroke of a far pin is a lay-up: P(hit) 0%, ending close.
4. **The drive:** `staging: driving to (...)`, with the club tucked.
5. **The re-measure and the approach:** `Ball re-measured from staging ...`,
   then `approach 1, 2, ...` small moves, then `Lined up in N looks ...`.
6. **The check:** `pre-swing check: ok`. The club lowers at the robot's back
   and right.
7. **The swing:** `downswing: asked S rad/s ...`, the head follows the ball,
   then `track: stopped ...` and `hit check: HIT / MISS / UNSURE: ...`.
8. `Game: stroke N: RESULT, D m from the pin`, then the next stroke starts from
   where the ball went.

**When it asks you something** (the only time to touch anything):

| Prompt | What to do |
|---|---|
| `N ball-like things in view (1: (x, y), 2: ...). Type the number of the ball` | Type the ball's number (positions from the cross: x ahead, y left). It ignores the others from then on |
| `Did the ball touch the pin? ... Type y or n` | Say what really happened |
| `HELP NEEDED: ... put it where the robot can see it ...` | Put the ball in view (ahead-right), then press Enter |

Type `s` at a prompt to end the game. **Don't touch the ball otherwise.**

**The end:** `Game over: HIT after N stroke(s) (the ball touched the pin)`,
which is success. Or `STOPPED` / `MAX STROKES` with the reason.

**To stop at any time:** the run-stop, or Ctrl-C in T3. Everything up to then
is saved in `output/games/<time>_game/`. **After a run-stop,** press Ctrl-C in T3,
release the run-stop, and start the game again: the robot doesn't notice by
itself that it can't move.

**For another game:** put the robot back on the cross, restart T1, place the
ball, and run `play.py` again. T2 can stay up.

### 2.7 On the real (WVH) course

The same, except:
1. **The mode:** `use_map: true` in `config/course.yaml`.
2. **T1** without `use_map:=false`, and with RViz:
   `ros2 launch ~/mini_golf/launch/mini_golf_nav.launch.py`.
3. **Localize:**
   - In RViz click **2D Pose Estimate**, click where the robot really is on
     the map, and drag the way it faces. The red laser points should land on
     the map's walls.
   - Check it, repeating until it says `LOCALIZED`:
     ```bash
     python3 ~/mini_golf/scripts/check_localization.py
     ```
4. **Set the pin:** run this, then click the pin in RViz with **Publish
   Point**:
   ```bash
   python3 ~/mini_golf/scripts/set_target.py --once
   ```
5. **Play:** `python3 ~/mini_golf/scripts/play.py --max-strokes 6`. The pin
   comes from `course.yaml`, and Nav2 drives on the map.
   - Localization is checked before every stroke.
   - If it's lost, it asks you to set the 2D Pose Estimate again: do it, then
     press Enter.
   - There's no tape cross and no T1 restart between games: the map frame
     doesn't move.

### 2.8 If something goes wrong

| What you see | What to do |
|---|---|
| The base heads for the ball, the box or a person; the club comes down near something | Run-stop |
| `depth from /camera/depth/image_rect_raw` at the start of a run, or `... is not published` | Restart T2, wait 10 s, run again (positions would be 10–40 cm off) |
| `Stroke 1: NOT FOUND (N ball-like things in view ...)` | It was run with `--no-ask`, so it couldn't ask which is the ball: take the other white things away, or run without `--no-ask` |
| It drives to or tracks something that isn't the ball | Take the white thing away; let the stroke finish or Ctrl-C |
| `not lined up: that would take the base more than 0.8 m ...` | It stopped rather than chase: the next stroke tries again |
| Shots go consistently left or right of the aim, or roll much further or shorter than planned | Recalibrate the swing on this floor (`calibrate_swing.py`, section 3) |

---

## 3. Testing one part at a time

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

## 4. Settings you might change

| What | Where |
|---|---|
| Test or real mode, target position | `config/course.yaml` |
| Target size and colour (bowling pin) | `target_shape` in `config/course.yaml` |
| Club length (24 in), club height (16 in), gripper tip height at the swing (38.5 cm) and when tucking (at least 80 cm) | `CLUB_REACH`, `CLUB_DROP`, `SWING_TIP_HEIGHT`, `TUCK_MIN_TIP_HEIGHT` in `src/mini_golf/robot_specs.py` |
| Measured club head position at impact (overrides the club length above) | `config/club.yaml`, written by `measure_club.py` |
| How far the ball rolls for each swing speed, and how straight | `config/swing_calibration.yaml`, written by `calibrate_swing.py` |
| Swing angles, arm extension, downswing speed and its limits | top of `src/mini_golf/manipulation/swing.py` |
| Tucked pose, basket limits | top of `src/mini_golf/manipulation/arm.py` |
| Claw open time and angles, startup arm moves | top of `src/mini_golf/manipulation/startup.py` |
| Ball colour threshold (white) | `WHITE_LOWER` / `WHITE_UPPER` in `src/mini_golf/perception/ball_detector.py` |
| Test-mode driving speed, how far to keep from the ball | top of `src/mini_golf/navigation/odom_drive.py` |
| Nav2 speed and tolerances | `config/nav2_params.yaml` |

---

## 5. Troubleshooting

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

## 6. Where things are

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
- [docs/technical.md](docs/technical.md): the technical guide: how each part works, with its maths and where it's implemented
- [docs/navigation.md](docs/navigation.md): how driving works (Nav2, test mode), the Nav2 setup, tuning
- [docs/path_planning.md](docs/path_planning.md): testing path planning without a robot
- [docs/simulator.md](docs/simulator.md): running the robot scripts against a simulated robot
- [docs/robot_testing.md](docs/robot_testing.md): step-by-step checks on the robot
- [PLAN.md](PLAN.md): the plan for a full autonomous game, and what's done so far
- The robot sessions' guides (`R1_Testing.md` ... `R5_Testing.md`) and their logs (`r1_output_*.tgz` ... `r6_output_*.tgz`) are no longer on `main`: they are on the `r6-results` branch (and each session's own `rN-results` branch). Their results are in `PLAN.md` section 8.
