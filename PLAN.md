# Plan: a full autonomous game of mini golf

This is the working plan for getting the Stretch 3 to play a whole game of mini
golf on its own. It is written so that someone new (a person, or another Claude
session) can pick up the work from here. Read it top to bottom once; after
that, the **Status** table (section 3) is the place to start.

**Keep this file up to date.** When you start, finish or change a work package,
update its row in section 3 and, if the design changed, the work package itself
(section 6). Add a line to the change log at the end.

Contents:

1. The goal and the rules
2. How the robot plays (the gameplay loop)
3. Status: what is done and what is left
4. Where things are now (the codebase in brief)
5. Design rules for new code
6. Work packages
7. Order of work
8. Robot sessions (time on the robot is limited)
9. Risks and open questions
10. Change log

---

**Robot sessions:** `R1_Testing.md` is the step-by-step guide and checklist for
the first robot session (R1), with the numbers to record.

## 1. The goal and the rules

The Stretch 3 holds a putter in its gripper and plays one hole of mini golf
with no help, except where the rules below allow it.

- **Start:** the robot starts at a known pose. The ball is placed somewhere on
  the floor.
- **Target:** a standard **white bowling pin** (38.1 cm tall, 12.1 cm across
  at its widest, 5.2 cm across at the base), standing near a known position.
  The hole is finished when **the ball touches the pin**. The pin usually
  won't fall over when hit. The target may change later (for example to a water
  bottle), so keep its description in config.
- **Hitting:** the ball may only be hit with the **wrist swing** of the club.
  The robot base must never push or touch the ball.
- **Strokes:** no stroke limit, but the aim is to finish in a few strokes.
- **Course:** no boundary. Obstacles are either on the map or found by the
  lidar. **No obstacle is lower than the lidar (17 cm)**, so the lidar sees all
  of them. Bank shots (off walls or obstacles) are allowed.
- **Don't get stuck:** the robot must not hit obstacles (base, arm or club). It
  must avoid leaving the ball where it can't be hit again, for example right
  against a wall. If the ball does get stuck, **a person moves it somewhere
  reachable**. The robot asks for this by logging a message and waiting for a
  key press.
- **Where:** the final run is on the **mapped WVH course** (`use_map: true`).
  Everything must also work in the **unmapped test room** (`use_map: false`),
  where positions are in the odometry frame and the target is measured from the
  start pose.

Choices made with the project owner (2026-12-03):

| Question | Decision |
|---|---|
| What counts as a hit | The ball's path reaches the pin, or the ball bounces or stops at the pin, or the pin moves. |
| How hard to hit | In between. Hard enough that a straight shot wouldn't stop short of the pin, not so hard that a miss rolls far. Plan for the ball to roll on about 0.5–1 m past the pin if it misses (`OVERSHOOT` in shot planning, tune it). |
| Ball out of sight behind an obstacle | Drive to a good viewing spot chosen with the last-seen position as a reference (it doesn't have to be exactly there, and must be reachable and clear), then search. |
| When help is needed | Log a message and wait for a key press in the terminal. |
| Changing the arm extension to line up | Allowed. |
| Target seen away from its set position | It will always be near its set position. Use the camera position when it is close to the set one; otherwise keep the set one. |

---

## 2. How the robot plays (the gameplay loop)

These are the agreed robot behaviours, in order. "World frame" means `map` on
the real course and `odom` in the test room. The work packages that implement
each step are in brackets (section 6).

### A. Before the game (once)

1. **Setup by a person.** The robot is at the start, with the club in the
   gripper, the ball on the floor and the pin standing. The pin's position is
   in `config/course.yaml`: on the course a map point (set by clicking it in
   RViz), in the test room `[ahead, left]` from the start. The navigation
   launch and the head camera are running.
2. **Localize.**
   - Course: check that AMCL's pose is right, and stop if not. *[done:
     `navigation/localization.py`]*
   - Test room: the start pose (odom) is the reference; work out the pin's
     odom position from it. *[done: `course.target_position(start_pose)`]*
3. **Get ready.** Home the joints, check the claw, and tuck the club so the
   robot can drive. *[done: `manipulation/startup.py`; the tuck pose becomes
   `arm.tuck()` in M2]*
4. **Know the obstacles.** Walls come from the map (course only). Everything
   else comes from the lidar, and what has been seen is remembered for planning
   later shots, not only for driving. The pin is an obstacle for driving but the
   goal for the ball. *[F2]*

### B. One stroke (repeats until the ball touches the pin)

5. **Know where the ball is.**
   - First stroke: full search (head sweep, then base turns). *[done: basic;
     P6]*
   - Later strokes: start from where tracking (step 13) saw the ball stop.
   - If the ball went out of sight, pick a reachable viewing spot near the
     last-seen point with a clear view of where it should be. Drive there, look
     where it should be first, then sweep. *[N3, P6]*
   - If it still isn't found, ask for help (step 15).
6. **Find the pin.** Whenever the pin is in view, detect it with the camera
   (white, pin-sized, standing on the floor) and confirm it with the lidar (a
   ~11 cm object at the right place). If it is close to the set position (within
   `TARGET_MATCH_RADIUS`, about 0.5 m), use the detected position for aiming;
   otherwise use the set one and log a warning. *[P3]*
7. **Plan the shot.** *[G1–G3]*
   - Sample many shot directions and strengths. For each, simulate the ball's
     roll on the obstacle grid (rolling friction, bounces off walls and
     obstacles), many times with the swing's measured scatter.
   - Score each shot by how likely it is to hit the pin. A shot that misses
     should leave the ball **playable** (somewhere the robot can stand and swing
     from) and closer to the pin.
   - Direct shots, bank shots and lay-ups (for example round a corner) all come
     out of the same search.
   - The pin is narrow: the ball's centre has to pass within about 5–6 cm of the
     pin's centre line (pin radius at ball height plus ball radius; measure it).
     That is about ±1° at 3 m, so long direct shots are often worse than a
     lay-up closer to the pin. The scoring handles this.
   - If no shot has a place for the robot to stand, the ball is stuck (step 15).
8. **Choose where to stand.** The robot faces along the shot direction with the
   ball where the club head passes, about 0.95 m off its right side (the exact
   offset depends on arm extension, M3). The base footprint and the club's swing
   arc must both be clear of obstacles; if not, the shot is rejected in step 7.
   *[done: basic `shot.shot_pose`; G2, M3]*
9. **Rough drive (fast).** With the club tucked (checked, never assumed), drive
   with Nav2 to a **staging pose**: the shot pose moved back about 0.4 m along
   the shot line. From there the ball is ahead and to the right, in view of the
   head camera. The ball is marked as an obstacle so the base keeps away from it.
   *[done: Nav2 with ball obstacle on the course; N1, N2, M2]*
10. **Precise approach (slow, camera).** Point the head at the ball. Measure the
    ball in `base_link` (median of a few frames), then correct in small steps
    using the driver's position-mode base moves:
    - turn in place until the heading matches the shot direction (odometry
      yaw);
    - drive straight forward or back until the ball is level with the club head
      along the heading;
    - set the arm extension so the club head reaches the ball's distance out to
      the side.

    Repeat until within tolerance. The base never comes closer to the ball than
    `MIN_BASE_TO_BALL`; if it would, back off and try again. *[N4]*
11. **Check before swinging.** The ball is still where the club head will pass
    (in `base_link`), the pin estimate is up to date, and the lidar sees nothing
    in the club's swing arc. If any check fails, go back to step 10, or to step 7
    if the ball moved. *[N5]*
12. **Swing.** *[M1, M2]*
    - Extend the arm and turn the club out **with the club high and turned to
      the backswing side**, then lower it, so the club never comes down on the
      ball.
    - Swing through the ball at the speed chosen in step 7.
    - The base stays still.
    - Afterwards, raise and tuck the club.
13. **Track the ball.** From the moment of the swing, follow the ball with the
    head at camera rate and record its path (a constant-velocity filter in the
    world frame). The base doesn't move until the ball has stopped (moved less
    than a few cm in about 1 s). If the ball disappears (behind an obstacle, or
    merged with the white pin in the image), record where it was last seen and
    how fast it was going, and wait long enough for it to have stopped.
    *[P1, P2, P4]*
14. **Did it hit the pin?** Judge from the track: the path came within the hit
    distance of the pin, or the ball changed direction or stopped at the pin, or
    it disappeared next to the pin. Then compare the pin's position before and
    after (camera and lidar): a move of more than about 2 cm is a hit. A hit ends
    the game. A miss tucks the club (already done) and goes back to step 5. If
    the evidence is unclear, ask the person to confirm (key press: `y` hit, `n`
    miss). *[P5, F4]*

### C. Special cases and the end

15. **Help.** If the ball can't be found, or is stuck (no playable shot):
    - stop, tucked, in a safe place;
    - log what is needed ("ball stuck at (x, y) next to the wall: move it
      somewhere open and press Enter");
    - wait for Enter;
    - search again (step 5).

    *[F4]*
16. **End.** When the pin is hit, stow the arm, stay put, and log the number of
    strokes and where each one went. *[G5, F5]*
17. **Always.**
    - The run-stop or Ctrl-C leaves the robot safe at any point.
    - Never drive with the club out.
    - On the course, re-check localization between strokes, and stop for help
      if it fails.

    *[M2, N6]*

---

## 3. Status: what is done and what is left

Update this table as work progresses.

- **Status:** `Done`, `In progress`, `Code ready` (written and passing offline
  tests, not yet run on the robot), `Partial`, `Not started`.
- **Robot-tested:** the date it was last checked on the robot.

### Already there before this plan (from `main`, 2026-12-03)

| Behaviour | Where | Status | Robot-tested |
|---|---|---|---|
| Two modes, course (map) and test room (odom); pin position from config or measured from the start | `game/course.py`, `config/course.yaml` | Done (renamed to target in F1) | yes (before this plan) |
| Set the target by clicking it in RViz | `scripts/set_target.py` (was `set_hole.py`) | Done | yes |
| Localization check before playing | `navigation/localization.py`, `scripts/check_localization.py` | Done (start only, course only) | yes |
| Startup: home, stow, claw check, club tucked | `manipulation/startup.py` | Done | yes |
| Arm moves that keep off the basket | `manipulation/arm.py` | Done (limits are placeholders) | partly |
| Ball detection (white, ball-sized, on the floor; rejects robot parts with no depth) | `perception/ball_detector.py` | Done for still frames (extended in P2) | yes |
| Ball search: head sweep (3 tilts), 3-frame confirmation, one 90° base turn | `perception/ball_search.py` | Partial (no hint, no relocation) | yes |
| Where to stand: club head at impact on the ball, facing the target | `game/shot.py`, `CLUB_HEAD_AT_IMPACT` | Partial (fixed extension; no obstacle check) | not checked |
| Drive to a pose with Nav2, ball marked as an obstacle (course) | `navigation/goal.py`, `navigation/ball_obstacle.py` | Done | yes |
| Drive on odometry around the ball (test room) | `navigation/odom_drive.py` | Partial (no obstacle avoidance, lidar stop only) | yes |
| Final approach controller | `navigation/final_approach.py` | Off (drove away from the goal on the robot, cause unknown) | failed |
| Swing sequence (extend, club out, lower, backswing, downswing) | `manipulation/swing.py` | Partial (speed control M1 and safe lowering/tuck M2 not yet tested on the robot) | partly |
| One shot end to end | `game/play.py`, `scripts/play.py` | Partial (one stroke, no tracking, guesses if no ball) | partly |
| Offline path-planning tools | `devtools/planning.py`, `launch/plan_only.launch.py` | Done | n/a |

### Work packages in this plan

| ID | Work package | Status | Robot-tested | Notes |
|---|---|---|---|---|
| F1 | Rename hole to target; world-frame helper; pin description in config | Code ready | | Branch `gp-f1-target-rename`. Nothing new to test on the robot; `set_target.py` and `play.py` get exercised in later sessions |
| F2 | Obstacle world model (map + remembered lidar) | Code ready | | Branch `gp-f2-obstacle-map`. Test with `run_obstacle_map.py` |
| F3 | Offline game simulator | Partial | n/a | Basics done (branch `gp-f3-sim-basics`): `sim_run.py` runs the R1 scripts. Still to do: fake Nav2/AMCL, robot body in the image, `sim_game.py` |
| F4 | Asking for help (log + key press) | Code ready | | Branch `gp-f4-help`. Test with `run_help.py` |
| F5 | Game log (per-stroke record) | Code ready | n/a | Branch `gp-f5-game-log`. `show_game.py` draws a log; used by `run_track.py` and `calibrate_swing.py` |
| M1 | Swing speed control | Code ready | | Branch `gp-m1-swing-speed`. Blocks M4 and real shot strength. Test with `run_swing.py --speed S` |
| M2 | Safe club lowering, tuck, "is tucked" guard | Code ready | | Branch `gp-m2-safe-swing`. Fixes the club landing on the ball. Test with `run_swing.py [--stop-before-downswing]`, `run_tuck.py` |
| M3 | Club head position vs arm extension (+ measuring script) | Code ready | | Branch `gp-m3-club-geometry`. Test with `measure_club.py` (writes `config/club.yaml`) |
| M4 | Swing calibration: speed to roll distance, direction scatter | Code ready | | Branch `gp-m4-swing-calibration`. Test with `calibrate_swing.py` (writes `config/swing_calibration.yaml`) |
| P1 | Head control: look at a point, follow without blocking | Code ready | | Branch `gp-p1-head-control`. Checked against URDF kinematics. Test with `run_look_at.py` |
| P2 | Ball detection rework (3D points, near the pin, fast mode) | Code ready | | Branch `gp-p2-ball-detection`. Test with `run_detection.py --frame base_link --n 20 [--pin X Y]` |
| P3 | Pin detection and fusion with the set position | Code ready | | Branch `gp-p3-target-detection`. Test with `run_target_detection.py --at X Y [--move-test]` |
| P4 | Ball tracking after the swing | Code ready | | Branch `gp-p4-ball-tracking`. Test with `run_track.py` (by hand), `--swing` later |
| P5 | Hit judgement | Not started | | Needs P3, P4 |
| P6 | Ball search from a hint | Not started | | Needs P1 |
| N1 | Nav2 in the test room (no map, odom frame) | Not started | | Fallback: odom_drive |
| N2 | Staging pose and rough drive, tuck guard | Not started | | |
| N3 | Viewing-spot selection | Not started | | Needs F2 |
| N4 | Precise camera-based approach | Not started | | Needs M3, P1, P2 |
| N5 | Pre-swing check | Not started | | |
| N6 | Localization re-check between strokes | Not started | | |
| G1 | Ball roll model (simulate a shot on the grid) | Code ready | | Branch `gp-g1-ball-model`. Tune `restitution` and check `decel` against R3 logs |
| G2 | Playability, standing spot and swing arc checks, distance-to-pin field | Not started | | Needs F2 |
| G3 | Shot selection (sampling and scoring) | Not started | | Needs G1, G2, M4 data |
| G4 | One stroke end to end (`run_stroke.py`) | Not started | | |
| G5 | Game loop (`play.py`) | Not started | | |

---

## 4. Where things are now (the codebase in brief)

Read `README.md` (how to run), `docs/navigation.md`, `docs/robot_testing.md`
and `docs/path_planning.md` for detail. In short:

```
scripts/          entry points (thin wrappers): play.py, run_*.py, go_to_goal.py, ...
src/mini_golf/    the package (scripts put src/ on sys.path; nothing to install)
  perception/     ball_detector.py (find_ball), ball_search.py (scan_for_ball)
  navigation/     goal.py (Nav2 go_to, map_pose, world_pose), final_approach.py (off), base.py
                  (turn_in_place, stop_base), odom_drive.py, ball_obstacle.py,
                  localization.py
  manipulation/   arm.py (move with basket limits), startup.py, swing.py
  game/           course.py (config, world_frame, target_position), shot.py (shot_pose,
                  line_up), play.py (play_hole)
  devtools/       planning.py (offline Nav2 planner tools)
  robot_specs.py  lidar mount, robot radius, club and arm measurements
  paths.py, ros_utils.py  file locations; run_node(), wait_for(), quaternion helpers
launch/           mini_golf_nav.launch.py (driver, lidar, AMCL, Nav2, RViz), plan_only.launch.py
config/           course.yaml, nav2_params.yaml, rviz/
assets/maps/      WVH map, keepout zones, simulator map
tests/            pytest (run: cd ~/mini_golf && python3 -m pytest -q -p no:anyio, after sourcing ROS)
```

Facts that matter for this plan:

- **Frames.** `find_ball()` reports in `ball_detector.FLOOR_FRAME`. `play.py`
  sets this to `course.world_frame()` (`map` or `odom`). It can also be
  `base_link`, which N4 needs.
- **Robot node.** Scripts run a `hello_helpers.hello_misc.HelloNode` through
  `ros_utils.run_node(name, fn, ...)`. The node spins in its own thread, so code
  can `time.sleep()` and read the latest messages.
- **Moves.** The installed `HelloNode.move_to_pose(pose, blocking)` takes no
  duration, but each joint's goal can be `position`, `(position, velocity)` or
  `(position, velocity, acceleration)`. The driver passes these to stretch_body
  (for the wrist yaw, `end_of_arm.move_by(v_r=, a_r=)`;
  `stretch_core/command_groups.py`). `arm.move(..., velocity=, acceleration=)`
  uses this (M1). Trajectory mode with `time_from_start` is an alternative if
  stretch_body caps the speed.
- **Base moves in position mode.** `translate_mobile_base` and
  `rotate_mobile_base` (relative moves) work through `move_to_pose`
  (`stretch_core/align_to_aruco.py` uses them). N4 uses these for small precise
  moves, instead of streaming `cmd_vel`.
- **Lidar** faces backwards (`LIDAR_YAW = pi`) and sits 0.17 m up. The
  costmaps read `/scan_filtered`.
- **Depth camera layer** in Nav2 is off by default (it sees the club).
- **The head camera** is mounted sideways (raw frames are rotated 90°), and
  runs at low resolution (`d435i_low_resolution.launch.py`, about 15 fps). A
  ball 3 m away is only about 10–20 px².
- **Club geometry** is in `robot_specs.py`: the club head is about 0.95 m
  right of `base_link` at extension 0.2 m and wrist yaw 0.
- **Test tools.** A fake-robot harness (fake HelloNode, fake TF and camera, fake
  Nav2) was written during the restructure but is **not in the repo**: it was
  in a temporary scratchpad. F3 rebuilds a better one in the repo.

---

## 5. Design rules for new code

So that work can be done without the robot and tested on the robot in short
sessions:

1. **Split each behaviour into a pure-logic part and a ROS part.** Maths,
   geometry, filters, planning and scoring go in functions with no ROS imports,
   with unit tests in `tests/`. The ROS part (subscriptions, moves) stays thin.
   Examples already in the repo: `final_approach.py`, `shot.shot_pose`,
   `odom_drive.route`.
2. **One test script per behaviour** in `scripts/` (`run_<behaviour>.py`).
   Each runs that behaviour alone on the robot, logs clearly what it measured,
   exits 0 on success, and writes any data to `output/<behaviour>/`. Add each
   script to the README table and to `docs/robot_testing.md` (what to set up,
   what to expect).
3. **Both modes.** Use one helper for the world frame (`course.world_frame()`,
   F1) instead of `if USE_MAP` branches scattered around. Positions passed
   between steps are always in the world frame, except in N4, which works in
   `base_link`.
4. **Constants at the top of each module**, with units and a short comment, as
   the existing code does. Things that describe the course, the pin, or measured
   calibration go in `config/` (YAML), not in code.
5. **Calibration files.**
   - `config/club.yaml` (M3): club head position against arm extension.
   - `config/swing_calibration.yaml` (M4): swing speed against roll distance,
     and the direction scatter.

   Scripts write these files; code reads them, with safe defaults if missing.
6. **Offline simulator first.** Every behaviour that moves the robot should also
   run against the F3 simulator before it goes to the robot.
7. **Safety.** Every drive goes through a guard that refuses to move unless the
   club is tucked (M2). Every move that can touch something stops on Ctrl-C.
8. **Git.** `golf-planning` is the base branch for this work; it holds this
   plan.
   - Implement each independent behaviour (work package) on **its own branch
     made from `golf-planning`**, named after the package, for example
     `gp-m1-swing-speed` or `gp-p3-target-detection`. A name like
     `golf-planning/m1` won't work, because git can't have a branch
     `golf-planning` and branches under `golf-planning/` at the same time.
   - When a package's offline tests pass, it can be merged into
     `golf-planning` so other packages can build on it.
   - **Merge to `main` only once the behaviour has been tested on the robot**
     (its "Robot-tested" entry in section 3 is filled in).
   - Update section 3 in the same branch as the work.
   - Don't push or open pull requests unless asked.
9. **Run the checks** before committing: `python3 -m pytest -q -p no:anyio`, and
   `python3 -m pyflakes` on changed files (ignore the
   `'_paths' imported but unused` warning in scripts).

---

## 6. Work packages

Each package lists what it is for, what to build, how to test it offline, when
it is ready for the robot, and how to test it there. Names of new files are
suggestions; keep to them unless there's a reason not to, and update this file
if you change them.

### F: Foundations

#### F1. Rename hole to target; world-frame helper; pin description

- **Why:** the target is a pin you hit, not a hole. Mode checks are repeated in
  several places.
- **Build:**
  - In `config/course.yaml`: `target: [x, y]` (map),
    `target_from_start: [ahead, left]` (test room), plus a `target_shape`
    block. The pin: `height: 0.381`, `max_diameter: 0.121`,
    `base_diameter: 0.052`, `diameter_at_ball_height` (measure, about 0.07), and
    `colour: white`.
  - In `course.py`, still accept the old `hole` / `hole_from_start` keys so
    existing setups keep working.
  - `course.world_frame()` returns `'map'` or `'odom'`.
  - `course.target_position(start_pose=None)` returns the world-frame target
    for either mode. The test room needs the pose the game started at, so the
    game records it once at the start.
  - `goal.world_pose(node, frame)` gives the robot pose in `map` (TF) or `odom`
    (driver odometry); `shot.line_up(node, ball, target)` picks Nav2 or the
    odometry driver for the mode.
  - Rename `scripts/set_hole.py` to `set_target.py`, keeping `set_hole.py` as a
    thin alias. Update `play.py`, `run_line_up.py`, the docs and the tests.
- **Offline test:** unit tests for config loading (new and old keys) and
  `target_position` in both modes.
- **Robot:** nothing new. Covered by any later session.

#### F2. Obstacle world model

- **Why:** shot planning, viewing spots and standing spots need to know where
  the obstacles are, including ones only the lidar has seen, in both modes.
- **Built:** `src/mini_golf/world/obstacles.py`.
  - **Pure part:** `ObstacleGrid` (5 cm cells) has two layers: `static` (map
    walls, map cells ≥ 65) and `seen_time` (lidar marks with the time last
    seen). Methods:
    - `is_free(x, y, clearance)`, `distance_to_obstacle(x, y)` (cached distance
      transform; outside the grid counts as free), `segment_clear(a, b,
      radius)`;
    - `ray_cast(start, angle, max_range, radius)` returns the last free point
      before a disc of that radius touches an obstacle, and the obstacle's
      normal there (the distance field's gradient), for bounces and lines of
      sight;
    - `add_points`, `clear_rays` (beams clear the cells they passed through, not
      the end), `forget_old` (marks unseen for 120 s are dropped);
    - `ignore_disc` (the pin: an obstacle for the robot, the goal for the ball);
    - `crop`, `copy`, `counts`, `from_occupancy`, `empty`.
    - `draw(grid, robot, points)` gives a picture.
  - **ROS part:** `ObstacleMap(node, frame, use_map, center)`.
    - Course: starts from `/map`. Test room: an empty 20 × 20 m grid around the
      start.
    - `update()` folds in the latest `/scan_filtered` (via `goal.setup`'s
      `node.nav_scan`, through `target_detector.lidar_points`, with the scan's
      timestamp). Returns beyond 5 m aren't marked.
    - `start()` runs it on a 0.5 s timer; `snapshot()` returns a copy for the
      planner.
    - Built ourselves rather than read from Nav2's costmap, so both modes are
      the same.
- **Offline test** (done):
  - `tests/test_obstacles.py`: cells, distances, marking and clearing, forgetting,
    ignored discs, segments, ray casts with normals, crop, copy, from a map,
    drawing;
  - in the sim (`tests/test_sim.py`, `sim_run.py --scenario boxes
    run_obstacle_map.py`): the walls, both boxes and the pin appear where they
    are in the scenario.
- **Robot-ready when:** it builds from real `/scan_filtered` without errors.
- **Robot test:** `scripts/run_obstacle_map.py` builds the map for 10 s,
  turning in place once. It saves `output/obstacles/grid.png` (map, lidar
  marks, robot) and prints how many cells are marked. Check by eye: boxes
  placed around the robot appear in the picture where they really are.

#### F3. Offline game simulator

- **Why:** robot time is limited. The whole loop (search, approach, swing,
  track, judge, plan, help) must be testable without the robot, including in
  CI-style pytest runs.
- **F3 basics: built** (`docs/simulator.md` has the usage). It covers:
  - `scripts/sim_run.py [--scenario S] [--speed N] SCRIPT [ARGS]` runs any
    robot script, unchanged, against a simulated robot.
    - `devtools/sim/fake_node.py`: `FakeHelloNode` is a real rclpy Node with
      in-memory subscriptions, publishers and timers. Joints move at set
      speeds, only in position mode, and goals copy the driver's
      one-goal-at-a-time rules. It provides base moves, `/joint_states`, and
      `FakeTF`.
    - `sensors.py`: the head camera (raw sideways 424 × 240 colour and depth,
      pose from URDF transforms) and the lidar.
    - `world.py`: the room, round boxes, a bowling-pin profile, the ball
      (rolling, bouncing, nudging the pin), and the club hitting the ball.
    - `runner.py`: an isolated ROS domain, `HelloNode` patched, and a
      simulated person that answers prompts.
    - `sim_time.py`: faster than real time.
    - `scenarios.py`: `open`, `club`, `empty`, `boxes`, `pin_touch`.
  - **Every R1 script ran in it:**
    - `run_detection` found the rendered ball within 4 mm;
    - `run_look_at` put it 0.5° from the image centre;
    - `run_tuck`, `run_help`, `run_swing --speed` (hit; speed measured);
    - `run_target_detection` gave camera+lidar within 5 mm;
    - `--move-test` saw the 1/2/3 cm pushes;
    - `run_track` (by hand, and `--swing`) stopped within 1 cm of the true
      rest;
    - `measure_club` gave a fit slope of −1.005;
    - `calibrate_swing`: three shots tracked to where they stopped, and the
      fit recovered the sim's physics (K 0.461 against 0.465, deceleration
      0.43 against 0.40).
  - **A bug the sim found in P3:** the lidar pin check rejected a pin a few
    beams wide (a far pin), because the cluster gap and width checks didn't
    allow for beam spacing. Fixed in `target_detector.lidar_estimate`, which
    now takes the scan's angle increment and expects ~88 % of the widest
    diameter at lidar height.
  - **A bug the sim found in P2/P4:** detection used the *latest* TF, not the
    TF when the image was taken.
    - While the head turns to follow the ball (1–2 rad/s, ~0.1 s camera
      delay), that put the ball tens of cm off.
    - The tracker then lost a 1.8 m shot and predicted it 6 m away.
    - Fixed: `ball_detector` (and the pin detector) look up TF at the image's or
      scan's timestamp (`_lookup_at`), falling back to the latest.
    - The fake TF keeps a 3 s history so the sim reproduces this.
  - Tests: `tests/test_sim.py` (physics, camera against the detector, lidar,
    and three scripts end to end).
- **Still to build (F3 full)**, needed from R2:
  - fake Nav2 (`NavigateToPose`) and AMCL;
  - the robot's own body and club in the camera picture;
  - `sim_game.py` with game scenarios (below).
- **Original plan for the full simulator**, in `src/mini_golf/devtools/sim/`
  (the basics above already cover the fake HelloNode, world and sensors):
  - `fake_robot.py`: a fake `HelloNode` with the same methods the code uses
    (`move_to_pose` including base moves and head, `get_robot_floor_pose_xya`,
    `get_tf`, mode switches, `home_the_robot`, `stow_the_robot`, the
    `joint_states` topic), a fake clock, and fake publishers and subscribers.
  - `world.py`: obstacles (map image or a list of shapes), the pin, and the ball
    with rolling friction, bounces with energy loss, and stopping. When the
    fake wrist yaw moves through the ball at a speed, the ball gets the
    calibrated initial speed and direction, plus noise.
  - `sensors.py`: a fake lidar (`/scan_filtered`) and a fake head camera:
    colour and depth images of the ball and the pin from the head pose, at a
    configurable fps, with noise, and the real topic names and encodings.
  - `nav.py`: a fake `NavigateToPose` action that teleports or drives the base
    along a straight line and fails into obstacles.
  - `scripts/sim_game.py --scenario NAME`: runs `play.py`'s game loop against a
    scenario: `straight`, `obstacle_between`, `round_corner`, `ball_on_wall`,
    `ball_lost_behind_box`, `test_room`. It prints a stroke-by-stroke summary and
    saves a top-down picture per stroke to `output/sim/`. Help prompts are
    answered by the scenario (for example, it moves the ball and "presses
    Enter").
  - Keep `rclpy`-free where possible so it runs fast. Where code needs real
    message types, import them; they work without a running ROS graph.
- **Offline test:** pytest runs the scenarios with a short timeout and checks
  that each ends with a hit or a help request as expected.
- **Robot:** n/a.

#### F4. Asking for help

- **Built:** `src/mini_golf/game/help.py`.
  - `prompt(node, message, choices=None)` logs the message and waits for a line
    on stdin.
    - It returns `''` for Enter, or one of `choices` (it asks again otherwise).
    - It returns `None` if stdin is closed.
    - It is used for "place the ball and press Enter" in the R1 scripts, with no
      safety moves.
  - `ask_for_help(node, reason, choices=None)`: stops the base (if a cmd_vel
    publisher exists), tucks the club if it isn't safe, logs `HELP NEEDED:
    <reason>` at ERROR level, then `prompt()`.
  - stdin is read in a thread, and the message is repeated every 30 s. F3's fake
    can pass `input_fn`.
- **Offline test** (done, `tests/test_help.py`): Enter, choices with a retry,
  closed stdin, the reminder, and tucking before asking.
- **Robot test:** part of any session: `scripts/run_help.py` asks, waits, and
  logs the answer.

#### F5. Game log

- **Built:** `src/mini_golf/game/record.py`.
  - `GameRecord(kind)` creates `output/games/<date>_<time>_<kind>/`.
  - `game.json` is rewritten atomically after every change, so a crash keeps
    everything. It holds the settings in use (course, target shape, club
    points, swing model), the strokes, events, help requests and the result.
  - Methods:
    - `stroke(**fields)` and `update(**fields)`: any fields, e.g. ball, shot,
      stance, status, rest;
    - `track(track)`, `image(name, bgr)` (`<n>_<name>.png`), `grid(grid)`
      (`obstacles.npz`), `event`, `help`, `finish`;
    - `jsonable()` stores named tuples, numpy values and tuples as plain JSON.
  - The game (G4/G5) should log, per stroke: ball before, the chosen shot
    (direction, speed, expected stopping area, P(hit)), the stance after
    alignment, the track, the result and help requests.
  - `scripts/show_game.py [DIR]` (default: the newest) prints a stroke-by-stroke
    summary and saves `game.png`: the obstacle map, the target, and per stroke
    the start, track, rest and stance.
  - Used already by `run_track.py` (kind `track`) and `calibrate_swing.py`
    (kind `calibration`, one stroke per shot), so R1's runs are logged.
- **Why:** this is the main way to learn from limited robot runs, and the data
  source for tuning G1 and M4.
- **Offline test** (done):
  - `tests/test_record.py`: JSON conversion, round trip with a track, image,
    grid, events and help; unique folders; `show_game` summary and picture;
  - a sim run of `run_track.py --swing` and of `calibrate_swing.py` wrote logs
    that `show_game.py` drew.

### M: Manipulation (the club)

#### M1. Swing speed control

- **Why:** strength is the main way to control distance. Before M1 every hit
  used the default speed (the old `arm.move(duration=)` always fell back).
- **Built:**
  - `arm.move(node, pose, velocity=, acceleration=)` sends each joint as
    `(position, velocity[, acceleration])` through `move_to_pose`, which
    already supports this. No separate trajectory client was needed. The basket
    clamping still applies.
  - `arm.move_and_measure(node, joint, position, ...)` sends the goal without
    blocking and samples `/joint_states` until the joint arrives.
    `arm.motion_summary(samples, through=)` gives the duration, the peak speed,
    and the speed where the joint passes an angle (the impact angle).
  - `swing.downswing(node, speed, acceleration, measure)` and
    `swing.swing(..., speed=, acceleration=, measure=)`.
    - Speed is limited to `MIN_DOWNSWING_SPEED`..`MAX_DOWNSWING_SPEED` (0.2–3.0
      rad/s; the maximum is a placeholder until R1).
    - `swing()` now returns `SwingResult(swung, motion)`.
    - With no speed the downswing uses the driver's default, as before.
  - `run_swing.py --speed S [--accel A]`: always measures and logs what was
    really reached.
  - If R1 shows the speed doesn't follow `--speed` (stretch_body capping it),
    try trajectory mode (`switch_to_trajectory_mode`) with `time_from_start`,
    or stretch_body's wrist_yaw motion limits (`params['motion']`).
- **Offline test** (done, `tests/test_arm.py`): goals carry
  velocity/acceleration only when asked; clamping; the speed limits; the speed
  reaches the downswing only; motion summary maths.
- **Robot-ready when:** the message is built and tested, and
  `scripts/run_swing.py --speed S` exists.
- **Robot test (session R1):**
  1. With no ball, run `run_swing.py` (default speed), then `--speed S` for
     S = 0.5, 1, 2, 3.
  2. Read the logged `measured peak ... at impact ...` line for each run.
     `/joint_states` arrives at about 15–30 Hz, so the peak from a short swing
     is rough.
  3. If S = 3 is reached easily, raise `MAX_DOWNSWING_SPEED` carefully and
     repeat.
  4. **Pass:** measured speed rises with S, and the maximum is noted in this
     file.
  5. Also: watch for the club flexing or slipping in the gripper at high speed,
     and note the speed where it starts.

#### M2. Safe club lowering, tuck, and "is tucked" guard

- **Why:** today `get_ready()` lowers the club straight down onto the ball's
  spot (wrist yaw 0 is the impact position, and the club bottom ends at 2.5 cm,
  below the top of the 4.3 cm ball). After the swing the club stays out and low,
  and the robot would drive like that.
- **Build:**
  - **New swing order** (done): tuck if needed, extend at the top, turn the club
    to the **backswing** yaw (`LOWER_YAW` = `BACKSWING_YAW`, away from the
    ball) while high, lower to swing height, optional `check()` (N5 plugs in
    here; returning False calls the swing off), downswing, then **raise the
    lift first** and `tuck()`. Raising before turning the wrist is a change from
    "follow through, then raise": turning back while low would sweep through the
    impact point again.
  - `arm.tuck(node)` (done): the startup end pose (lift 1.05, extension 0.2,
    wrist yaw 3.05). Moves: lift first, then extension, then wrist yaw through
    the front. Moves already in place are skipped, so startup makes exactly the
    same moves as before. `arm.tuck_moves(joints)` is the pure part.
  - `arm.is_tucked(node)`, `arm.safe_to_drive(node)` (done): read `/joint_states`
    (`node.joint_state`). Stowed (extension ≤ 3 cm, wrist yaw ≥ 3.0) also
    counts as safe to drive.
  - **Drive guard** (done): `navigation/drive_guard.require_safe_arm(node)`,
    called by `goal.go_to`, `odom_drive.go_to` and `base.turn_in_place`. It
    tucks automatically if needed, logging that, and refuses to drive if
    `/joint_states` hasn't arrived. Future base moves outside N4's fine moves
    must call it too.
    N4 deliberately drives with the club out (it needs the arm extended to line
    up). Those moves are small, slow, and checked by N5.
  - Measure the real basket limits (`MIN_LIFT`, `MIN_WRIST_PITCH`) and the
    swing's lowest safe lift in R1, and write them into `arm.py`.
  - Open question for R1: the tuck keeps the extension at 0.2 m, so the arm end
    is ~7 cm outside the base footprint. Check whether retracting further is
    safe with the club inside (it may hit the mast); if so, lower
    `arm.TUCK_EXTENSION`.
- **Offline test:**
  - unit test that the swing sequence never commands wrist yaw near the impact
    angle while the lift is low before the downswing;
  - unit test that `is_tucked` reads joint states correctly;
  - a drive with the club out tucks first.

  Done: `tests/test_arm.py` (with `tests/fake_arm.py`, a fake node that keeps
  joint states), from the tucked, stowed and after-swing poses.
- **Robot-ready when:** the above pass.
- **Robot test (R1):**
  1. `run_swing.py` with no ball: watch the new order. The club must be high
     and turned back before it lowers, and rise before it turns in afterwards.
  2. Then place a ball at the impact spot. Run the sequence up to the downswing
     (`--stop-before-downswing`) and check the club doesn't touch the ball.
  3. Run `run_tuck.py` from several arm poses.
  4. **Pass:** nothing touches the basket, floor or ball; `is_tucked` is true
     after a tuck and false otherwise.

#### M3. Club head position against arm extension

- **Why:** N4 uses the arm extension to fix the ball's distance out to the
  side, so the club head's `base_link` position has to be known for any
  extension. `CLUB_HEAD_AT_IMPACT` is calculated from measurements by hand, at
  one extension.
- **Build:**
  - `manipulation/club.py`:
    - `club_head_at_impact(extension)` returns `(x, y)` in `base_link`. Read it
      from `config/club.yaml`, fitting a **straight line** through the measured
      points (least squares; one point uses the formula's slopes). If the file
      is missing, use the `robot_specs` formula.
    - `extension_for_offset(y)` is the inverse, clamped to 0–0.5 m.
    - `FACE_ANGLE` is the direction the face pushes the ball, or None.
    - `ClubModel`, `load()`, `save()` and `face_angle_from()` are the pure parts.
  - `swing.CLUB_HEAD_AT_IMPACT` is `club.club_head_at_impact(ARM_EXTENSION)`, so
    `shot.shot_pose` uses the measured value once `club.yaml` exists.
  - `scripts/measure_club.py [--extensions ...] [--no-save]` (built):
    1. lower the club at the backswing side, then turn it slowly to the impact
       angle (no ball yet);
    2. for extensions 0.05, 0.15, 0.2, 0.3, 0.45 m: move the arm, point the head
       at the club head, ask the person (F4 `prompt`) to place the ball touching
       the middle of the face, on its front side;
    3. measure it in `base_link` (P2 `measure_ball`, 10 frames);
    4. at 0.2 m, ask the person to slide the ball ~10 cm along the face, which
       gives `face_angle`;
    5. raise and tuck the club, then write `config/club.yaml`, logging each point
       against the hand measurements and the fitted slope.
- **Offline test** (done):
  - `tests/test_club.py`: the formula, the fit and its inverse, one point,
    clamping, save/load, face angle;
  - a dry run of the script with a fake arm and simulated readings (writes a
    correct file, ends tucked, lowers only at the backswing side).
- **Robot-ready when:** P2's `base_link` detection works (or run it with the
  current detector set to `base_link`).
- **Robot test (R1):** run `measure_club.py`.
  - **Pass:** the points form a straight line (logged slope about -1: the
    extension moves the head straight out), and the 0.2 m point is within a few
    cm of the hand measurements (0.954 m to the right).
  - Commit the new `config/club.yaml`.
  - Note the face angle here: if it isn't near 0, the ball won't go where the
    robot faces, and `shot_pose` has to turn the robot to allow for it (G2/N4).

#### M4. Swing calibration

- **Why:** shot planning needs to know, for each swing speed, how far the ball
  rolls and how much the direction scatters, on the real floor.
- **Built:**
  - `scripts/calibrate_swing.py --speeds 1 1.5 2 2.5 --repeats 3 [--no-save]`.
    For each shot:
    1. guide the person (F4 `prompt`) to place the ball at the club head
       (`swing.CLUB_HEAD_AT_IMPACT`, measured in `base_link`): "move it 3 cm
       forward, 2 cm further out", until within 2 cm;
    2. measure the ball (odom) and the robot's heading;
    3. swing at the speed, measured (M1), with the head aimed along the shot
       before the downswing and `tracker.track_shot` after it (P4);
    4. append a row to `output/calibration/swings_<time>.csv`, plus a track CSV
       per shot.

    At the end it fits and writes `config/swing_calibration.yaml`.
    `--fit-only CSV...` refits saved shots with no robot.
  - The fit, `game/shot_model.fit(shots)`:
    - roll distance = **K × speed²**, by least squares. Launch speed ∝ wrist
      speed, and the roll is v0²/(2a);
    - rolling deceleration: the median over tracks of a quadratic fit of
      distance against time, up to the first point within 2 cm of where the
      ball ended;
    - direction bias and standard deviation relative to the robot's heading
      (this includes any club face angle);
    - relative distance scatter;
    - the calibrated speed range.
    - Only shots seen stopping are used, and those that moved more than 5 cm.
  - `ShotModel`:
    - `distance(speed)`, `speed_for_distance(d)` (clamped to the calibrated
      range), `launch_speed(speed)`, `max_distance`;
    - `sample(speed, rng)` gives a noisy `(distance, direction)`, for G3's
      Monte Carlo;
    - `shot_model.MODEL` is loaded at import, with rough defaults if there's no
      file.
  - Game code should pass `MODEL.decel` to `tracker.track_shot`
    (`tracker.DECEL` is only the placeholder default).
- **Offline test** (done):
  - `tests/test_shot_model.py`: the fit recovers K, deceleration, bias and
    scatter from synthetic shots with tracks; no tracks; non-moving shots
    ignored; the inverse and clamping; the sampled scatter; save/load; the CSV
    round trip; placement hints.
  - A dry run of the script (fake arm, simulated placements and tracks) ended
    tucked, wrote the CSVs and recovered the model; `--fit-only` refit them.
- **Robot-ready when:** M1, M2, P2 and P4 are done (all are).
- **Robot test (R1/R2):** run it in open floor, 3–5 speeds × 3 repeats (about
  20 min).
  - **Pass:** distance rises smoothly with speed.
  - Record the longest reachable shot and the direction scatter in this file,
    because they drive the planner design (for example, a 3° scatter means long
    direct shots are rarely worth it).
  - Re-run on the WVH course floor before the final run if it is a different
    surface.

### P: Perception

#### P1. Head control

- **Built:** `perception/head.py`.
  - `look_at(node, point, frame, blocking=True, velocity=None)`.
    - Pan is the horizontal angle from the pan axis (TF `link_head_pan`) to the
      point in `base_link`. Tilt is the angle from horizontal at the tilt axis
      (TF `link_head_tilt`).
    - The pure part is `pan_tilt_for(point, pan_axis, tilt_axis)`.
    - It clamps to the URDF limits: pan -3.9..1.5, tilt -1.53..0.79. A pan
      past 1.5 to the left wraps round the right side if that is in range.
    - **Checked against forward kinematics on the robot's URDF**
      (`stretch_description`, expanded with xacro): the optical axis ends up
      within 0.7° of the point for points ahead, to the sides, behind, and at the
      ball's impact spot. The camera sits a few cm off the tilt axis, which is
      ignored.
  - `follow(node, point, frame)`: non-blocking, at most every 0.1 s, skips
    changes under 0.02 rad.
  - `pixel_correction(u, v, k)` gives the `(d_pan, d_tilt)` to centre a raw-image
    pixel. The camera is mounted sideways: raw +u is world "down", raw -v is
    world "right". The URDF agrees (`CAMERA_ROTATED_CCW`).
  - `angle_off_axis(node, point, frame)`: how far a point is from the camera's
    centre line, used by the robot test.
- **Offline test** (done, `tests/test_head.py`): pan/tilt signs and wrapping,
  clamping, the pixel correction for the sideways camera, follow rate limiting.
  F3 can add a check that the fake camera sees the point in the image centre.
- **Robot test (R1):**
  1. Place the ball and run `scripts/run_look_at.py X Y [--frame base_link]` for
     its position (try ahead, to the right where the club hits at about
     `0.0 -0.95`, and behind on the right).
     - It saves `output/look_at/look_at.png` with a cross at the centre and logs
       how far the detected ball is from the centre line.
     - **Pass:** under about 3°.
  2. Then `run_look_at.py --follow` while a person slowly rolls the ball: the
     head should keep it in view.

#### P2. Ball detection rework

- **Why:** N4 needs the ball in `base_link` with cm accuracy. Tracking needs a
  fast detector run on every frame. The ball next to the white pin merges into
  one white blob.
- **Built** (`find_ball(node)` works the same for existing callers):
  - `detect_ball(node, frame=None, roi=None, exclude=(), quiet=False)` returns
    a `Detection(x, y, z, u, v, radius_px, depth, frame)`. The pixel, size and
    depth are there for P4's region of interest.
    - `frame` overrides `FLOOR_FRAME` (`base_link` works: its z = 0 is the
      floor);
    - `roi = (u0, v0, u1, v1)` limits the search to a raw-image region;
    - `quiet` stops the per-blob log lines.
    - `find_ball()` takes the same options and returns `(x, y)`.
  - **Near the pin:** `exclude=[pin_exclusion(x, y, course.TARGET_SHAPE)]`.
    - Each white pixel with valid depth is placed in 3D in the detection frame.
    - It is removed if it lies within the pin's radius *at its height* of the
      axis, plus 5 mm and 1.5 pixel widths at that range. The profile is
      interpolated: base diameter at the floor, `diameter_at_ball_height` at
      the ball's centre, `max_diameter` from 11.4 cm up. Edge pixels take depth
      from slightly off the object.
    - The pixels right next to removed ones are cleared too, which stops false
      balls on the pin's edge.
    - Pixels with no depth are otherwise kept.
    - **Found in the sim while writing `R1_Testing.md`:** the first version
      (base radius below 5 cm, widest above) left a rim of the widening pin
      joined to the ball, so a ball touching the pin was never found. Fixed.
    - Now, in the sim: found on 10 of 10 frames at 1.0–1.3 m (within ~7 mm,
      biased away from the pin), about 3 of 10 at 1.9 m, with no false balls.
    - P3 supplies the pin position during play.
  - `measure_ball(node, frame, n=5)` returns
    `BallMeasurement(x, y, spread, count)`: the median over n fresh frames, or
    None if the ball was seen on half or fewer of them. Used by N4, N5 and M3.
  - `wait_for_fresh_frames(node, timeout)` is now shared with `ball_search`.
    The confirmation logic in `ball_search` is unchanged.
  - **Speed:** about 1 ms per frame at 424 × 240, and about 7 ms with the pin
    exclusion, so it can run on every frame (15 fps) for tracking.
- **Offline test** (done, `tests/test_ball_detector.py`):
  - the `Detection` fields and frame;
  - ROI in and out;
  - a ball touching a white pin top (one merged blob) is not found without the
    exclusion and is found with it;
  - the exclusion's height and radius rules;
  - `measure_ball` median, spread and too few sightings.
- **Robot test (R1):** `run_detection.py --frame base_link --n 20`, with the
  ball at about 0.5, 1, 2 and 3 m.
  - **Pass:** position spread under about 1 cm at 1 m and about 3 cm at 3 m;
    distance error against a tape measure of a few cm.
  - Then with the ball touching the pin: `run_detection.py --frame base_link
    --n 20 --pin X Y` still finds the ball.

#### P3. Pin detection and fusion

- **Built:** `perception/target_detector.py`. The pure parts are
  `camera_estimate`, `lidar_estimate`, `fuse` and `exclusion`; the ROS parts are
  `camera_points`, `lidar_points`, `locate_target` and `measure_target`.
  - **Camera:** white pixels with valid depth go to 3D (the
    `ball_detector.pixels_to_points` helper, shared with P2). Then:
    - keep points below the pin's height;
    - find the densest 2 cm cell within 0.6 m of the expected position, and take
      the points within `max_diameter` of it;
    - they must be at least 30 points, start below 8 cm, reach 20 cm up, be no
      wider than the pin + 5 cm across the line of sight, and **stand alone**:
      the ring just outside holds under 0.3× as many points, so a wall is
      rejected;
    - the centre is their median, pushed away from the camera by π/4 × the mean
      radius (only the near half is visible).
    - Limitation: a pin within about 0.22 m of a wall or another white object
      fails the isolation check. The lidar or the set position is used then.
  - **Lidar:** `/scan_filtered` (needs `goal.setup`, which subscribes as
    `node.nav_scan`) goes through TF. Then:
    - find clusters of returns (gaps over 3 cm split them) within 0.6 m;
    - take the one whose end-to-end width is within 5 cm of `max_diameter`
      (the pin is ~11–12 cm wide at the lidar's 17 cm);
    - its centre is pushed back by π/4 × radius.
  - **Fusion:** `locate_target(node, expected, shape, frame)` returns
    `TargetEstimate(x, y, source, camera, lidar)`.
    - Detections more than 0.5 m (`MATCH_RADIUS`) from the set position are
      ignored.
    - If camera and lidar agree within 3 cm they are averaged
      (`camera+lidar`); otherwise the camera wins, then the lidar, then
      `config`.
    - It is stored as `node.target_estimate`.
  - `measure_target(node, expected, shape, frame, n)`: the median of n readings,
    for P5's before/after check.
  - `exclusion(estimate, shape)` gives the pin for P2's `exclude=`.
- **Offline test** (done, `tests/test_target_detector.py`):
  - synthetic visible-half pin surfaces (with a real pin profile) are found
    within 1.5 cm;
  - a white wall, a low white box, and a pin far from where it should be are
    rejected; a pin 0.5 m in front of a wall is found;
  - lidar finds the pin within 1.5 cm and rejects a 40 cm object;
  - the fusion rules; `measure_target` median.
  - A dry run through `locate_target` with a backwards-mounted lidar (yaw π, as
    on the robot) gave the pin within 2 mm.
- **Robot test (R1):** `scripts/run_target_detection.py --at X Y` (`base_link`,
  measured with a tape). Stand the pin at 1, 2 and 3 m, at different angles.
  - It prints camera, lidar and fused positions and saves a debug picture.
  - **Pass:** found at least to 3 m; repeated readings within 2 cm; a white
    object that isn't a pin isn't accepted.
  - Also check the minimum change P5 can detect: `--move-test`, then push the
    pin 1, 2 and 3 cm and note which moves are detected (camera and lidar
    separately: both are logged).

#### P4. Ball tracking after the swing

- **Timing with the arm (found while building P4):** the driver's
  `follow_joint_trajectory` server runs **one goal at a time**.
  - A new goal takes over from a running one. The old motion carries on, but its
    blocking `move_to_pose` returns early.
  - A new goal within 0.2 s of the last, while that one is still running, is
    rejected.
  - So the head can't follow the ball while the arm moves. Tracking runs
    **after the downswing, before the follow-through**: the club stays down at
    the follow-through angle until the ball has stopped.
  - `swing.swing(..., before_downswing=, after_downswing=)` provides those
    hooks. `SwingResult` gained an `after` field (the `Track`).
  - `head.follow` sends at most every 0.25 s.
- **Built:** `perception/tracker.py`.
  - **Pure part:**
    - `BallFilter`, a constant-velocity Kalman filter (x, y, vx, vy) with a
      Mahalanobis gate (99.9 %).
    - `is_stopped(points, now)`: the detections over the last 1 s are all within
      3 cm of their mean, with at least 5 of them. It is decided from the
      detections, not the filter's speed.
    - `predicted_rest(position, velocity)`: constant rolling deceleration
      `DECEL` = 0.4 m/s², a **placeholder until M4**.
    - `run_tracker(frames, start, ...)`, the loop:
      - the filter starts at the **first detection** within 4 m of the start
        (by the first frame after the downswing the ball is already moving),
        with a 3 m/s velocity uncertainty;
      - three rejected detections in a row that agree **restart the filter**
        (a bounce);
      - search a ±60 px window around the predicted pixel, or the whole image
        after 3 missed frames;
      - "stopped" only once it has moved 5 cm or after 3 s (a missed ball
        stays put);
      - "lost" when unseen for longer than max(1.5 s, predicted time to stop +
        1 s).
  - **ROS part:**
    - `aim_before_swing(node, ball, direction, frame)` points the head 1 m
      ahead along the shot.
    - `track_shot(node, start, frame, exclude=, wait_for_motion=)` runs the
      loop on each new colour frame (`ball_detector.project` gives the
      window) and follows with the head.
    - It returns a `Track(status, points, last_seen, last_velocity,
      predicted_rest, duration)`; status is `stopped` / `lost` / `timeout`.
  - Recording tracks for F5 and G1 tuning: `run_track.py` writes a CSV per
    track; F5 will log them in games.
- **Offline test** (done, `tests/test_tracker.py`, simulated 15 fps rolls with
  1 cm noise, starting 0.5 s after the hit):
  - a straight roll stops within 3 cm of the true rest point;
  - missed frames and a short occlusion are handled;
  - lost behind an obstacle: the last seen point and the predicted rest are
    within 0.4 m;
  - a bounce off a wall is followed; a missed ball stays put;
  - a still ball until it is rolled by hand; glare 1.5 m away is ignored;
  - the hooks run around the downswing (`tests/test_arm.py`).
  - A dry run of `track_shot` against a fake camera streaming a rolling ball
    gave the rest within 4 mm.
- **Robot-ready when:** P1 and P2 are done.
- **Robot test (R1, then R3):** `scripts/run_track.py [--pin X Y]`; R3 uses
  `--swing [--speed S]` (robot already lined up).
  1. R1, without swinging: the person rolls the ball by hand from near the robot
     (slow, medium and fast). The robot tracks it and reports where it stopped.
     Compare with a tape measure.
     - **Pass:** keeps up with medium rolls; stop point within about 5 cm;
       sensible `lost` when the ball rolls behind a box.
     - Note the fastest roll it can follow.
  2. R3: track real shots (`run_track.py --swing`, later `run_stroke.py`).
  3. Also measure the real rolling deceleration from the saved CSVs (or M4),
     and set `tracker.DECEL`.

#### P5. Hit judgement

- **Build:** `game/hit.py`, pure logic.
  - `judge(track, target_before, target_after, shape)` returns
    `HIT` / `MISS` / `UNSURE`, with the reason.
  - **HIT** if any of these:
    - a track point (or the line between two points) passes within
      `hit_distance` (pin radius at ball height + ball radius + 1 cm) of the
      pin;
    - the ball changes direction sharply or stops within 15 cm of the pin;
    - the pin moved more than `PIN_MOVED` (about 2 cm, from P3's test).
  - **UNSURE** if the ball was lost within about 30 cm of the pin while heading
    towards it.
  - **MISS** otherwise.
  - The ROS wrapper measures the pin before the swing and after the ball stops.
    On `UNSURE`, it asks the person (F4, y/n).
- **Offline test:** unit tests with recorded or synthetic tracks for each case.
- **Robot test (R2):** `scripts/run_hit_check.py`. The robot watches the pin
  while a person rolls the ball by hand: at the pin, just past it (about 5 cm
  miss), and well past it. **Pass:** correct answer in most cases; false hits
  are the worse mistake.

#### P6. Ball search from a hint

- **Build:** in `perception/ball_search.py`,
  `find_ball_from_hint(node, hint)`, where the hint is the predicted rest
  position, the last-seen point and its uncertainty.
  1. `look_at` the hint and check a few frames (with P2 confirmation).
  2. Sweep a small area around it.
  3. Do the full sweep (existing).
  4. If still not found and the hint is out of range or blocked from view, go to
     a viewing spot (N3) and repeat steps 1–3 there.
  5. Then ask for help (F4).

  Remove `FALLBACK_BALL_DISTANCE` guessing from the game; keep it only for the
  old one-shot script if wanted. Allow `MAX_BASE_TURNS` = 3 for a full circle.
- **Offline test:** with F3, the ball hidden behind a box is found after moving
  to a viewing spot.
- **Robot test (R2):** `scripts/run_search.py --hint X Y`. Put the ball near the
  hint, then away from it, then behind a box. **Pass:** found quickly near the
  hint; found after moving when hidden.

### N: Navigation

#### N1. Nav2 in the test room

- **Why:** in the test room `odom_drive` has no obstacle avoidance, but the
  test room must also handle obstacles.
- **Build:** a launch option `use_map:=false` for `mini_golf_nav.launch.py`.
  - Run Nav2 without `map_server` or AMCL. Publish a static `map`→`odom`
    identity transform, so goals in `odom` work and `map` is the same as `odom`.
  - Make the global costmap a rolling window (for example 20 × 20 m) with no
    static layer.
  - Same planner and controller as on the course.
  - Then `goal.go_to` works in the test room with goals in `odom`, and the ball
    obstacle works too (publish it in the world frame).
  - Keep `odom_drive` as a fallback (`course.yaml: test_room_driver: odom_drive`).
- **Offline test:** launch dry-run (as the restructure checks did) and the plan_only-style
  planner test with a rolling global costmap.
- **Robot test (R2):** in the test room, `go_to_goal.py X Y YAW` in odom
  around a box. **Pass:** plans round the box and reaches the goal.

#### N2. Staging pose and rough drive

- **Build:** in `game/shot.py`:
  - `staging_pose(shot_pose, backoff=0.4)`: the shot pose moved back along its
    heading.
  - `drive_to_staging(node, ball, shot)`: tuck guard (M2), mark the ball as an
    obstacle, `go_to` the staging pose. On failure, try a different shot (back to
    G3, which excludes the failed stance).
  - Check that the staging pose itself is free (G2).
- **Offline test:** unit tests for the geometry; F3 run.
- **Robot test (R2):** part of `run_approach.py` (N4).

#### N3. Viewing-spot selection

- **Build:** `navigation/viewpoint.py`, pure logic.
  - `choose_viewpoint(world, point, robot_pose)` returns a reachable pose that:
    - is free for the robot footprint, with margin;
    - is 1.0–2.5 m from the point, with a clear line of sight from the head to
      the point (`segment_clear` at camera height ignores low things, but all
      obstacles are taller than the lidar, so use the 2D grid);
    - prefers poses close to the robot and close to the last-seen point, facing
      it.
  - Sample candidates on rings around the point and score them. If the
    last-seen point itself is fine, use a pose near it (as agreed: a reference,
    not a requirement).
- **Offline test:** unit tests on synthetic grids (a point behind a box, a point
  in a corner, a point in open floor).
- **Robot test:** with P6 in R2.

#### N4. Precise camera-based approach

- **Why:** Nav2 stops within 15 cm and 14°. The pin needs about ±1° and a
  couple of cm.
- **Build:** `navigation/approach.py`.
  - **Pure part:**
    `plan_correction(ball_in_base, shot_dir_in_base, club_head(ext), limits)`
    returns the next small move: rotate by θ, or translate by d, or set the
    extension. It respects `MIN_BASE_TO_BALL` and the extension range, and
    reports when everything is within tolerance (heading `±0.5°`, along-track
    `±1 cm`, out to the side `±1 cm`, all configurable).
  - **ROS part:** `align(node, shot)`.
    1. Switch to position mode.
    2. Point the head at the ball (P1).
    3. Measure the ball in `base_link` (P2 `measure_ball`).
    4. Compute the shot direction in `base_link` from the world-frame shot
       direction and the odometry yaw (odometry is precise over short moves).
       Alternatively, if the pin is in view, from the measured pin position.
    5. Apply the correction:
       - `rotate_mobile_base` and `translate_mobile_base` via `move_to_pose`
         (small relative moves);
       - the arm extension (the club can stay raised and turned back while the
         arm extends).
    6. Repeat (at most about 8 iterations).
    7. If it can't converge, or the ball would be closer to the base than
       allowed, back off to the staging pose and retry once, then report
       failure.
  - Decide what to do with the old `final_approach.py` (off): delete it or
    keep it for reference, and update `docs/navigation.md`.
- **Offline test:** unit tests for `plan_correction` (converges from errors up
  to 20 cm and 15°, never violates `MIN_BASE_TO_BALL`, sign checks for the
  backwards lidar / sideways camera). Also an F3 run with a noisy fake camera.
- **Robot-ready when:** P1, P2 and M3 are done (M3 can use its default
  formula).
- **Robot test (R2):** `scripts/run_approach.py [--ball X Y]`. It finds the
  ball, picks a straight shot towards the pin, drives to staging, aligns, and
  stops (no swing). It logs the final errors.
  - **Pass:** final errors within tolerance.
  - Check the club head is over the ball: lower the club with `--show`, which
    lowers it at the backswing yaw and then rotates slowly to just short of the
    ball. A person checks with a tape measure.
  - Repeat from three different approach angles.

#### N5. Pre-swing check

- **Build:** `game/preswing.py`.
  - **Pure part:** `check(ball_in_base, club_head, lidar_points_in_base, arc)`
    returns `ok` or a list of problems:
    - the ball is more than 2 cm from the club head line;
    - lidar points are inside the swing arc's area, i.e. the disc swept by the
      club from backswing to follow-through around the wrist, plus margin.
  - **ROS part:** gathers the measurements (P2 `measure_ball`, the latest scan),
    and re-measures the pin if it is in view.
- **Offline test:** unit tests.
- **Robot test (R2):** inside `run_approach.py --check`. Put a box in the swing
  arc: refused. Move the ball 5 cm: refused. Clear: ok.

#### N6. Localization re-check between strokes

- **Build:** call `localization.check()` at the start of each stroke on the
  course. If it fails, ask for help (F4): "set 2D Pose Estimate and press
  Enter".
- **Offline test:** F3 with a fake AMCL.
- **Robot test:** in R4 games.

### G: Game logic

#### G1. Ball roll model

- **Built:** `game/ball_model.py`, pure logic.
  - `simulate(grid, start, velocity, target=, target_radius=, params=)` rolls
    a ball on a `world.obstacles.ObstacleGrid`. It returns `BallPath(points,
    rest, hit_target, closest, contacts, time)`.
  - Constant rolling deceleration: `Params.decel`;
    `params_from_model(shot_model.MODEL)` takes it from the M4 calibration.
  - Bounces off obstacles: the velocity is reflected about the grid's normal
    (`ObstacleGrid.normal`, the distance-field gradient), keeping
    `Params.restitution` of the speed (0.6, **to tune**).
  - The target is checked exactly as a disc along each step, so the pin's own
    cells should be removed with `grid.ignore_disc`. The ball stops where it
    first touches it.
  - Adaptive steps: 1–10 cm, small only near obstacles or the target. It stops
    under 1 cm/s, after 20 bounces, or after 60 s.
  - `launch_velocity(speed, direction)`.
  - **Speed:** about 0.13 ms per 2 m/s shot (plan target 1 ms), so G3 can run
    tens of thousands of rollouts per stroke without vectorising.
- **Offline test** (done, `tests/test_ball_model.py`):
  - a straight roll (v²/2a, time v/a); no grid;
  - a bounce off a wall at 45° in and out, losing speed;
  - hitting the pin (contact point); a miss reports how close; too slow to
    reach;
  - never ending inside a wall, from 24 directions; starting inside an
    obstacle;
  - a bank shot round a wall to a hidden target, found near the mirror-image
    aim;
  - agrees within 6 cm with the simulator's independently written physics;
  - speed.
- **Robot test:** compare with logged real shots (F5) from R3, then tune `e` and
  the deceleration.

#### G2. Playability, stance and swing arc checks, distance-to-pin field

- **Build:** `game/feasibility.py`, pure logic.
  - `stance_ok(world, ball, direction)`: the shot pose for that direction (M3,
    nominal extension) is free for the footprint (radius 0.27 m + margin), the
    staging pose is free, and the swing arc is free.
  - `playable(world, ball)`: at least one direction, out of K evenly spaced (for
    example 36), has `stance_ok` and isn't pointing straight into a wall.
  - `distance_field(world, target)`: the shortest ball-path distance from every
    free cell to the pin, with ball-radius clearance (Dijkstra on the grid).
    Used to score how good a rest position is ("closer by ball path, not just in
    a straight line").
- **Offline test:** unit tests on grids: open floor is playable; a ball 3 cm
  from a wall can't be hit away from the wall in most directions; a corner
  pocket isn't playable; the distance field goes round a wall.

#### G3. Shot selection

- **Build:** `game/shot_planner.py`, pure logic.
  1. Candidate directions: all directions with `stance_ok` (for example every
     2°, refined to 0.5° near good ones).
  2. Candidate speeds: from M4's range. For direct lines to the pin, also the
     speed that reaches the pin plus `OVERSHOOT`.
  3. For each candidate, simulate N noisy launches (M4 `sample_launch`, for
     example N = 30) with G1.
  4. Score = `P(hit) × W_HIT` + mean over misses of the rest-position value.
     The value is `-distance_field(rest)`, with a large penalty if the rest
     position isn't `playable`, and a smaller penalty near walls.
  5. Prefer the best score.
  6. Return the top candidates (so N2 can fall back) with their predicted rest
     area.
  7. If no candidate has `stance_ok`, the ball is stuck: ask for help.
  - Speed: coarse to fine so planning takes under about 10 s.
  - Logs the top 5 and saves a picture (paths drawn) to the game log.
- **Offline test:**
  - unit tests on scenarios: straight open shot picks the direct line; pin
    behind a box picks a bank or lay-up; ball near a wall picks a shot away from
    it;
  - a check that rest positions are playable;
  - F3 full games: hits in a few strokes on `straight`, `obstacle_between` and
    `round_corner`.
- **Robot test:** R3 (single strokes) and R4.

#### G4. One stroke end to end

- **Build:** `game/stroke.py`.
  - `play_stroke(node, state)`: (re)locate the ball (P6), locate the pin (P3),
    plan (G3), stage (N2), align (N4), check (N5), swing (M1/M2), track (P4),
    judge (P5).
  - It returns the result and the new ball hint.
  - Each step logs to F5.
  - On failure of one step, retry or fall back as described in each package;
    otherwise ask for help.
  - `scripts/run_stroke.py`: one stroke from wherever the robot is, then stop.
- **Offline test:** F3 scenario runs.
- **Robot test (R3):** single strokes, starting with short straight shots
  (1–2 m) in open floor, then with an obstacle, then a bank shot. Record each
  stroke's predicted against actual rest position (F5).

#### G5. Game loop

- **Build:** rewrite `game/play.py` as `play_game(node)`.
  1. Setup: localization (course) or start-as-origin (test room), startup,
     obstacle map.
  2. Loop `play_stroke` until a hit.
  3. Handle help requests.
  4. Re-check localization between strokes (course).
  5. End: tuck or stow, then report.

  `scripts/play.py` runs it. Keep a `--one-stroke` option.
- **Offline test:** F3 full scenarios.
- **Robot test (R4):** full games in the test room, then on the WVH course.

---

## 7. Order of work

All the work that only needs a computer should be done before each robot
session, so that a session only runs scripts. Many packages are independent and
can be done in parallel (by different people or sessions).

```
Before R1 (independent):     F1, F4, M1, M2, M3, P1, P2, P3, P4 (all of it: R1 tracks
                             hand-rolled balls), M4 (script + fit: R1 calibrates if time)
                             Nice to have: F3 basics (fake robot + fake camera, enough to
                             run the scripts), F2 pure part + run_obstacle_map.py, F5, G1
Before R2:                   F2 ROS part, F3 (ball physics, fake Nav2), N1, N2, N3, N4, N5,
                             P5, P6
Before R3:                   G2, G3 (using R1/R2 calibration), G4
Before R4:                   G5, N6, tuning from R3 logs
```

Dependencies, for picking work:

- **M4** needs M1 + M2 + P2.
- **P4** needs P1 + P2.
- **P5** needs P3 + P4.
- **N4** needs P1 + P2 (+ M3).
- **N3** and **G2** need F2.
- **G3** needs G1 + G2 + an M4 model; synthetic defaults are fine offline.
- **G4** needs most of the above.
- **G5** needs G4.

---

## 8. Robot sessions

Plan each session as a checklist. Before a session, every script it uses must
run against the F3 simulator. Bring: ball (and a spare), the pin, a tape
measure, masking tape, 2–3 boxes taller than 17 cm.

At the start of every session:

1. `stretch_free_robot_process.py`, `stretch_robot_home.py`,
   `stretch_robot_stow.py`.
2. T1: the navigation launch (`use_map` as needed); T2: the camera.
3. `git pull` on the robot and run pytest.

After the session: commit the data in `output/` that matters (calibration YAML
goes in `config/`), update the **Status** table and the numbers in this file.

### R1: measurements and single abilities (no driving)

| # | Script | Package | About |
|---|---|---|---|
| 1 | `run_swing.py` (no ball), `run_swing.py --stop-before-downswing` (with a ball), `run_tuck.py` | M2 | 15 min |
| 2 | measure the real basket limits and lowest swing lift | M2 | 10 min |
| 3 | `run_swing.py --speed S` (no ball) | M1 | 15 min |
| 4 | `measure_club.py` | M3 | 15 min |
| 5 | `run_detection.py --frame base_link --n 20` at 0.5–3 m, and `--pin X Y` with the ball touching the pin | P2 | 15 min |
| 6 | `run_target_detection.py` at 1–3 m, plus pin-move sensitivity | P3 | 15 min |
| 7 | `run_look_at.py`, `--follow` | P1 | 10 min |
| 8 | `run_track.py` with hand-rolled balls | P4 | 15 min |
| 9 | `calibrate_swing.py` (if 1–5 went well) | M4 | 20–30 min |
| 10 | `run_obstacle_map.py`, `run_help.py` | F2, F4 | 5 min |

Record in this file: maximum wrist speed, basket limits, club table, detection
spread, pin detection range, tracking limits, and the swing calibration summary.

### R2: driving and lining up (no full strokes)

| # | Script | Package |
|---|---|---|
| 1 | test room: `go_to_goal.py` round a box (N1) | N1 |
| 2 | `run_approach.py` from three angles, with `--show` and `--check` | N2, N4, N5 |
| 3 | `run_search.py --hint` (near, far, behind a box) | P6, N3 |
| 4 | `run_hit_check.py` with hand-rolled balls | P5 |
| 5 | (if not done in R1) `calibrate_swing.py` | M4 |

### R3: single strokes

`run_stroke.py`:

1. straight 1–2 m;
2. straight 3 m;
3. with a box between ball and pin;
4. a bank shot;
5. a ball near a wall (should choose to play it away from the wall, or ask for
   help).

Tune G1 (`e`, deceleration) and `OVERSHOOT` from the logs.

### R4: full games

`play.py`:

1. test room: 2–3 games with different layouts;
2. WVH course: localize, set the pin, and play 2–3 games.

Note strokes per game and every help request, with its cause.

---

## 9. Risks and open questions

- **Wrist speed and power.** If the wrist yaw can't swing fast enough, the
  longest shot may be short (find out in R1, M1/M4). Mitigations: more lay-ups;
  a longer or heavier club head; using the arm extension or lift in the swing.
- **Aiming accuracy.** About ±1° at 3 m. The swing's own scatter may be larger.
  The planner (G3) should then prefer getting close first. Know the scatter
  early (M4).
- **Tracking a fast ball** at about 15 fps with a camera whose head moves
  slowly, and can't move at all until the downswing has finished (one driver
  goal at a time, see P4). Mitigations: aim the head ahead of the shot before
  swinging, use a wider view (higher tilt), and lean more on prediction and the
  search afterwards.
- **Ball next to the pin** merges in the white mask (handled in P2/P5). The pin
  usually doesn't fall, so hit detection leans on the track.
- **The final approach that drove away** (`final_approach.py`). N4 uses
  position-mode relative moves instead, which avoids the `cmd_vel` controller.
  Still, check signs (backwards lidar, sideways camera) with unit tests and a
  slow first robot run.
- **Floor surface** on the WVH course may differ from the test room: re-run M4
  there.
- **Detected obstacles that move or disappear** (people walking by). F2 decays
  marks over time and clears cells the lidar sees through.
- **Open question:** what if the ball comes to rest touching the pin without a
  clear track (for example placed there by a person)? For now: treat it as a hit
  only if the track shows contact or the pin moved; otherwise ask (F4).

---

## 10. Change log

- 2026-12-03: first version, from the agreed task description (sections 1–2)
  and the code on `main` after the restructure merge.
- 2026-12-03: git rule: one branch per work package, made from `golf-planning`;
  merge to `main` only after robot testing.
- 2026-12-03: F1, M2, M1, P1, P2 implemented and merged into `golf-planning`
  (offline tests only; status "Code ready"). Changes from the plan as written:
  M1 uses `move_to_pose`'s `(position, velocity, acceleration)` goals instead of
  a separate trajectory client; M2's follow-through raises the club before
  turning the wrist; P2's pin exclusion works on 3D points rather than
  projecting a cylinder into the image.
- 2026-12-03: `R1_Testing.md` (how to test everything before and during R1, the
  checklist and the numbers to record). Writing it found that a ball touching
  the pin wasn't detected; P2's pin exclusion now follows the pin's profile.
- 2026-12-03: F2 (obstacle map, `run_obstacle_map.py`), F5 (game log,
  `show_game.py`, used by `run_track.py` and `calibrate_swing.py`) and G1 (ball
  roll model, 0.13 ms per shot) implemented and merged into `golf-planning`.
- 2026-12-03: F3 basics: `sim_run.py` runs the R1 scripts against a simulated
  robot. It found two bugs, both fixed: the lidar pin check ignored beam
  spacing, and detection used the latest TF instead of the image's.
- 2026-12-03: F4, M3, P3, P4, M4 implemented and merged into `golf-planning`
  ("Code ready"). Findings and changes:
  - the driver runs one trajectory goal at a time, so tracking runs between the
    downswing and the follow-through (`swing()` hooks), and `head.follow` is
    limited to 4 Hz;
  - the tracker starts its filter at the first detection (not at the resting
    ball) and restarts it after bounces;
  - the camera pin detector rejects white objects that continue past the pin's
    width (walls), so a pin within ~0.2 m of a wall is found by the lidar only;
  - M4 models distance as K·speed², with the deceleration from the tracks;
  - order of work: all of P4 and M4 are before R1, since the R1 checklist uses
    them.
