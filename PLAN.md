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

**The session guides and logs** (`R1_Testing.md` ... `R5_Testing.md`,
`r1_output_*.tgz` ... `r6_output_*.tgz`), named below, are no longer on `main`
(2026-12-09): they are on the `r6-results` branch, and each on its session's
`rN-results` branch.

**Robot sessions:** R1 ran on 2026-12-03 and R2 on 2026-12-05
(`R1_Testing.md`, `R2_Testing.md` were their guides). Their results, and what
they changed, are in section 8 ("R1 results", "R2 results"). R2 got through
3.6; the approach (3.7) failed and is fixed offline; 3.7 to 3.10 move to R3.

**Where things stood before R2 (2026-12-05):** everything planned before R2 is built and
passes the offline tests and the simulator: R1's fixes (P2 robot-body mask, P4
tracking noise, M4 distance model), F3's fake Nav2, N1–N5, P5, P6, G2 and the
track analysis tool. None of it has run on the robot yet. **The club has been
replaced** by a stiffer one since R1, so R2 starts by re-checking and
re-measuring everything that depends on the club (M2's heights, M1's speeds,
M3's `club.yaml`, M4's calibration including the leftward bias). Next after
R2: G3 and G4 (single strokes, R3).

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
| What counts as a hit | The ball touches the pin. R1 showed the pin **never moves** when the robot hits the ball into it, and the detector **never identified a ball touching the pin** (the camera can see it; the detector just didn't pick it out), so a hit is judged from the track (P5), which doesn't depend on that. |
| How hard to hit | In between. Hard enough that a straight shot wouldn't stop short of the pin, not so hard that a miss rolls far. Plan for the ball to roll on about 0.5–1 m past the pin if it misses (`OVERSHOOT` in shot planning, tune it). |
| Ball out of sight behind an obstacle | Drive to a good viewing spot chosen with the last-seen position as a reference (it doesn't have to be exactly there, and must be reachable and clear), then search. |
| When help is needed | Log a message and wait for a key press in the terminal. |
| Changing the arm extension to line up | Allowed. |
| Target seen away from its set position | It will always be near its set position. Use the camera position when it is close to the set one; otherwise keep the set one. |

Learned in R1 (2026-12-03, confirmed with the project owner 2026-12-04):

| Finding | What it means |
|---|---|
| The ball leaves about **28° left** of the robot's heading at every speed (±4°) | Real, not a measurement error: the club meets the ball when it is straight out and stays in contact as it turns forward, curving the ball left. The robot must face about 28° right of where the ball should go (`shot_model.MODEL.direction_bias`). Re-measure if the club changes. |
| The robot's body hides the club's impact spot from the head camera | The ball can't be measured where it is hit. Scripts place it 20 cm in front and slide it back; the game must measure it from further away and make the last move by odometry (N4, N5). |
| A white square on the robot is sometimes taken for the ball | Lost or wrong tracks. The ball detector must ignore the robot's own body (P2 follow-up). |
| The floor of the test room is carpet | The calibration (M4) is for carpet; the WVH course may differ. |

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
   - The pin is narrow: the ball's centre has to pass within about 6.4 cm of
     the pin's centre line (pin radius at ball height, 4.3 cm measured in R1,
     plus the ball's 2.1 cm). That is about ±1.2° at 3 m, so long direct shots are often worse than a
     lay-up closer to the pin. The scoring handles this.
   - If no shot has a place for the robot to stand, the ball is stuck (step 15).
8. **Choose where to stand.** The robot faces **about 28° right of the shot
   direction** (the swing's measured leftward bias, M4), with the ball where
   the club head passes: about 0.75 m off its right side at extension 0.2 m
   (measured, `config/club.yaml`; it changes with the extension, M3). The base footprint and the club's swing
   arc must both be clear of obstacles; if not, the shot is rejected in step 7.
   *[done: `shot.shot_pose` with the bias (N2); the obstacle checks: G2]*
9. **Rough drive (fast).** With the club tucked (checked, never assumed), drive
   with Nav2 to a **staging pose**: the shot pose moved back 0.5 m along its
   heading. From there the ball is ahead and to the right, in view of the
   head camera. The ball is marked as an obstacle so the base keeps away from it.
   In the test room: Nav2 with `use_map:=false`, or odometry round the ball.
   *[done: `shot.drive_to_staging` (N2); N1; M2's tuck guard]*
10. **Precise approach (slow, camera).** The camera can't see the ball at the
    club head (R1: the robot's body is in the way), so the robot lines up with
    the ball a little **ahead** of the club head, where it can be seen
    (`PRE_IMPACT_AHEAD`, about 20 cm), then makes the last move blind. Point
    the head at the ball. Measure the ball in `base_link` (median of a few
    frames), then correct in small steps using the driver's position-mode base
    moves:
    - turn in place until the heading matches the shot heading (odometry
      yaw);
    - set the arm extension so the club head reaches the ball's distance out to
      the side (or, out of the arm's range, sidestep);
    - drive straight forward or back until the ball is `PRE_IMPACT_AHEAD` in
      front of the club head along the heading.

    Repeat until within tolerance, then drive straight forward
    `PRE_IMPACT_AHEAD` on odometry. The base never comes closer to the ball than
    `MIN_BASE_TO_BALL`. *[done: `navigation/approach.py` (N4)]*
11. **Check before swinging.** The ball was within tolerance at the last
    camera measurement and the blind move went as commanded (odometry), the pin
    estimate is up to date, and the lidar sees nothing
    in the club's swing arc. If any check fails, go back to step 10, or to step 7
    if the ball moved. *[done: `game/preswing.py` (N5), the swing's `check`]*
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
    merged with the white pin in the image, where the detector didn't identify it in R1), record where it was last seen and
    how fast it was going, and wait long enough for it to have stopped.
    *[P1, P2, P4]*
14. **Did it hit the pin?** Judge from the track: the path came within the hit
    distance of the pin, or the ball changed direction or stopped at the pin, or
    it disappeared next to the pin. R1 showed the pin doesn't move when hit and a
    ball touching the pin wasn't identified by the detector, so a pin before/after check doesn't
    help. Instead, after the ball should have stopped, look for it: a ball
    found away from the pin is a miss; a ball that vanished at the pin and
    isn't found anywhere else is a likely hit. A hit ends the game. A miss tucks the club (already done) and goes back to step 5. If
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
  tests, not yet run on the robot), `Robot-tested` (run on the robot and works,
  with follow-ups listed), `Needs work` (run on the robot and something must
  change), `Partial`, `Not started`.
- **Robot-tested:** the date it was last checked on the robot. The notes say
  what was and wasn't checked; section 8 has the R1 numbers.

### Already there before this plan (from `main`, 2026-12-03)

| Behaviour | Where | Status | Robot-tested |
|---|---|---|---|
| Two modes, course (map) and test room (odom); pin position from config or measured from the start | `game/course.py`, `config/course.yaml` | Done (renamed to target in F1) | yes (before this plan) |
| Set the target by clicking it in RViz | `scripts/set_target.py` (was `set_hole.py`) | Done | yes |
| Localization check before playing | `navigation/localization.py`, `scripts/check_localization.py` | Done (start only, course only) | yes |
| Startup: home, stow, claw check, club tucked | `manipulation/startup.py` | Done | yes |
| Give the robot the club (`give_club.py`, added in R1) | `manipulation/startup.py` `hand_over_club` | Done | 2026-12-03 |
| Arm moves that keep off the basket | `manipulation/arm.py` | Done (`MIN_LIFT` 0.86 measured in R1; `MIN_WRIST_PITCH` still a placeholder) | 2026-12-03 |
| Ball detection (white, ball-sized, on the floor; rejects robot parts with no depth) | `perception/ball_detector.py` | Done for still frames (extended in P2) | yes |
| Ball search: head sweep (3 tilts), 3-frame confirmation, base turns | `perception/ball_search.py` | Done; up to 3 base turns (a full circle) and the search from a hint since P6 | yes (one turn) |
| Where to stand: club head at impact on the ball, facing the target | `game/shot.py`, `CLUB_HEAD_AT_IMPACT` | Done (turns for the swing's bias since N2; obstacle checks in G2) | not checked: R2 (`run_approach.py`) |
| Drive to a pose with Nav2, ball marked as an obstacle (course) | `navigation/goal.py`, `navigation/ball_obstacle.py` | Done | yes |
| Drive on odometry around the ball (test room) | `navigation/odom_drive.py` | Partial (no obstacle avoidance, lidar stop only) | yes |
| Final approach controller | `navigation/final_approach.py` | Off (drove away from the goal on the robot, cause unknown) | failed |
| Swing sequence (extend, club out, lower, backswing, downswing) | `manipulation/swing.py` | Done (M1 speed, M2 order; any extension since N4) | 2026-12-03 (old club; re-check with the new club in R2) |
| The whole hole | `game/play.py` (G5), `game/stroke.py` (G4), `scripts/play.py` | Code ready (sim: one-stroke hits and a lay-up then a hit) | not yet (R4) |
| Offline path-planning tools | `devtools/planning.py`, `launch/plan_only.launch.py` | Done | n/a |

### Work packages in this plan

| ID | Work package | Status | Robot-tested | Notes |
|---|---|---|---|---|
| F1 | Rename hole to target; world-frame helper; pin description in config | Code ready | | Branch `gp-f1-target-rename`. Nothing new to test on the robot; `set_target.py` and `play.py` get exercised in later sessions. Pin values measured in R1 (8.6 cm at ball height) |
| F2 | Obstacle world model (map + remembered lidar) | Robot-tested | 2026-12-03 | Test room only: walls and boxes roughly where they are. Error not measured; not yet run with the map (course) |
| F3 | Offline game simulator | Partial | n/a | Basics done (branch `gp-f3-sim-basics`): `sim_run.py` runs the R1 scripts. Pin profile updated to R1's measurements. The arm, gripper, club and the wrist label (R1's false ball) are in the picture and the arm links in the fake TF (`gp-p2-robot-body-mask`). Fake Nav2 done (branch `gp-f3-fake-nav2`). Fake AMCL and map done (course mode, `devtools/sim/fake_amcl.py`). `sim_game.py` isn't needed (`sim_run.py ... play.py`); the shots follow R2's calibration (`use_calibrated_swing`), so R1-like shots are out of date |
| F4 | Asking for help (log + key press) | Robot-tested | 2026-12-03 | Prompts used throughout R1's scripts; no errors |
| F5 | Game log (per-stroke record) | Robot-tested | 2026-12-03 | Logged R1's tracks and calibration runs (`r1_output_20261203.tgz` on branch `r1-results`) |
| M1 | Swing speed control | Robot-tested | 2026-12-05 | New club (R2): impact speed within ~2 % of the asked speed from 0.6 to 2.5 rad/s; **top speed ~2.5 rad/s** (3.0 asked gave 2.5; a higher `MAX_DOWNSWING_SPEED` not tried); the club never slips or twists. Not measured: 0.5 rad/s and the default speed |
| M2 | Safe club lowering, tuck, "is tucked" guard | Robot-tested | 2026-12-05 | New club (R2): the tuck, `give_club.py` and the lowering clear everything; swing tip height 0.385 m (lift 0.445), ~1.5 cm under the club head; `CLUB_DROP` 0.37 m. Not checked: `MIN_WRIST_PITCH` |
| M3 | Club head position vs arm extension (+ measuring script) | Robot-tested | 2026-12-05 | New club (R2): `config/club.yaml` slope ≈ −1; at 0.2 m the head is (−0.018, −0.713); face angle 8.4°. The putter head is 27 cm long along its face (`feasibility.PUTTER_HEAD_LENGTH`) |
| M4 | Swing calibration: speed to roll distance, direction scatter | Robot-tested | 2026-12-05 | New club (R2), 18 shots at 0.6–2.5 rad/s: the distance **flattens above 2 rad/s** (~1.77 m), so a table model replaces the power law (`shot_model.distance_table`; scatter 3 % against 17 %); bias **+12.2° ± 3.2°** (was 28.5°); deceleration 0.17 m/s². Longest roll ~1.8 m |
| P1 | Head control: look at a point, follow without blocking | Robot-tested | 2026-12-03 | Picture upright; look-at lands on the ball; follow kept up with every robot-hit speed. **Not measured:** the angle error. The club's impact spot can't be seen at all |
| P2 | Ball detection rework (3D points, near the pin, fast mode) | Robot-tested (partly) | 2026-12-05 | Calibration placement and tracking worked with the new club (no false balls on the robot). R2 3.7 showed white things on the floor taken for the ball: `detect_balls`, `detect_ball(near=)`, `ball_candidates` added (branch `gp-approach-fixes`). R3: `debug_body.png` (club lowered): the mask covers the arm, wrist and its marker, not the floor. **Not tested:** error, spread, range, the ball touching the pin |
| P3 | Pin detection and fusion with the set position | Robot-tested | 2026-12-03 | Always found within 3.5 m. **Not tested:** reading spread, a white box near the pin, push sensitivity (not needed: the pin doesn't move) |
| P4 | Ball tracking after the swing | Robot-tested | 2026-12-05 | R2's 21 calibration tracks: rms 1.3 / 1.5 cm along / across (R1: 3.4 / 5.7), one jump over 10 cm (R1: 47); the jumps follow the head's speed (correlation 0.67): `HEAD_MOTION_SIGMA` 0.031 from `analyze_tracks.py`. Not measured: the stop-point error against a tape |
| P5 | Hit judgement | Needs work | 2026-12-07 | R4: hit checks 6/6 right, then 3 right and **1 false hit** (a 4-point track whose first point, 6 cm from the pin, was taken as is: the running median doesn't smooth a track's ends). On strokes, the 2 HITs touched the pin or came very close (the person couldn't tell) |
| P6 | Ball search from a hint | Needs work | 2026-12-07 | R4 (10 searches): found from the hint, and twice by driving to a viewing spot (behind the box). Every sweep that "found" it far from the hint had locked onto tape or another small white object on the floor |
| N1 | Nav2 in the test room (no map, odom frame) | Robot-tested | 2026-12-05 | `use_map:=false`: planned round a box and reached the goal. `test_room_driver` is still `odom_drive` by default |
| N2 | Staging pose and rough drive, tuck guard | Needs work → fixed offline | 2026-12-05 | R2: drove over the ball when `--ball` was 30 cm off (the drive was planned round the wrong spot). Fixed: the ball is checked with the camera before driving (branch `gp-approach-fixes`). Re-test in R3 |
| N3 | Viewing-spot selection | Code ready | | Branch `gp-n3-viewpoint`: `navigation/viewpoint.py`. With P6 in R3 |
| N4 | Precise camera-based approach | Robot-tested | 2026-12-07 | R4 (18 runs): lines up within 0.3 cm and 0.3° when it gets there; the ball hidden under the tucked arm at the last looks is followed on odometry, and one ball-like thing in view is trusted when the ball isn't where expected (both added in R4). The re-measure from staging is 8–13 cm (once 41 cm) from the first look. Once stopped by the 0.8 m travel limit. Club placement: see G4 |
| N5 | Pre-swing check | Robot-tested | 2026-12-07 | R4: called off swings for the club's own shaft (returns 16–20 cm from the wrist, 3.5–4.7 cm beside its line): `CLUB_SELF_WIDTH`, and the area now starts at the club's measured angle. Then rightly called off three strokes with a box in the swing arc (the box between ball and pin, its near side unseen at the first look); the stroke now re-plans with the lidar's view from there (`stroke.MAX_REPLANS`) |
| N6 | Localization re-check between strokes | Code ready | | `game/play.py` checks before every stroke on the course and asks for the 2D Pose Estimate once if it fails. Tested in the sim with the fake AMCL (`course_lost`: lost during a drive, found before the next stroke). Robot: R6 |
| G1 | Ball roll model (simulate a shot on the grid) | Code ready | | Branch `gp-g1-ball-model`. Tune `restitution` and check `decel` against R2/R3 logs (R1's 0.10 m/s² is doubtful) |
| G2 | Playability, standing spot and swing arc checks, distance-to-pin field | Robot-tested (refusals) | 2026-12-05 | `game/feasibility.py`. R2: both stance refusals (a box in the swing path) were right. Now allows for the 27 cm putter head (13.5 cm either side of the ball) |
| G3 | Shot selection (sampling and scoring) | Code ready | | Merged into `golf-planning` 2026-12-07: `game/shot_planner.py`, `scripts/plan_shot.py`. Under 1 s per plan |
| G4 | One stroke end to end (`run_stroke.py`) | Needs work | 2026-12-07 | R4 (14 strokes on the robot): 2 HIT, 4 MISS, 2 failed (travel limit, pre-swing check), 2 stuck (the box), 3 stopped by hand. The tracker lost the ball after the swing and locked onto tape or other small white objects: every far-off "rest" came from that. One mis-hit: the club was positioned wrongly at impact |
| G5 | Game loop (`play.py`) | Code ready | | `game/play.py` (`play_game`, `next_step`), `scripts/play.py`. Not run in R4 (time): R5 |

---

## 4. Where things are now (the codebase in brief)

Read `README.md` (how to run), `docs/navigation.md`, `docs/robot_testing.md`
and `docs/path_planning.md` for detail. In short:

```
scripts/          entry points (thin wrappers): play.py, run_*.py (one per behaviour: tuck, swing,
                  look_at, detection, target_detection, track, hit_check, search, approach,
                  line_up, obstacle_map, help), go_to_goal.py, measure_club.py,
                  calibrate_swing.py, give_club.py, set_target.py, show_game.py,
                  analyze_tracks.py, sim_run.py
src/mini_golf/    the package (scripts put src/ on sys.path; nothing to install)
  perception/     ball_detector.py (detect_ball, measure_ball, pin exclusion), robot_body.py
                  (the robot-body mask), ball_search.py (scan_for_ball, find_ball_from_hint),
                  head.py (look_at, follow), target_detector.py (the pin), tracker.py
  navigation/     goal.py (Nav2 go_to, map_pose, world_pose), approach.py (N4), viewpoint.py
                  (N3), drive_guard.py, odom_drive.py, ball_obstacle.py, base.py,
                  localization.py, final_approach.py (off)
  manipulation/   arm.py (moves with basket limits, tuck), swing.py, club.py (club.yaml model),
                  startup.py
  game/           course.py, shot.py (shot pose with the bias, staging, N2's drive),
                  feasibility.py (G2), preswing.py (N5), hit.py (P5), shot_model.py (M4),
                  ball_model.py (G1), record.py (game logs), help.py, shot_planner.py (G3),
                  stroke.py (G4), play.py (G5)
  world/          obstacles.py (the obstacle grid and map)
  devtools/       sim/ (the simulator, fake Nav2), track_analysis.py, planning.py
  robot_specs.py  lidar mount, robot radius, club and arm measurements
  paths.py, ros_utils.py  file locations, Nav2 params rewrites; run_node(), wait_for(), quaternions
launch/           mini_golf_nav.launch.py (driver, lidar, AMCL or use_map:=false, Nav2, RViz),
                  plan_only.launch.py
config/           course.yaml, club.yaml, swing_calibration.yaml, nav2_params.yaml, rviz/
assets/maps/      WVH map, keepout zones, simulator map
tests/            pytest (run: cd ~/mini_golf && python3 -m pytest -q -p no:anyio, after sourcing
                  ROS; ~2.5 min, most of it simulator runs)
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
- **Club geometry** (for the old club; re-measured in R2 with the new one) is measured in `config/club.yaml` (R1): the club head is
  about 0.75 m right of `base_link` at extension 0.2 m and wrist yaw 0, and
  moves out 1:1 with the extension. Heights are in `robot_specs.py`, measured in
  R1: the gripper tip is 6 cm below the `joint_lift` value (the URDF's grasp
  point is wrong for this), the swing puts it 43 cm up (lift 0.49), and tucking
  needs it at least 80 cm up (lift 0.86).
- **The camera can't see the club's impact spot**: the robot's body is in the
  way. A ball 20 cm in front (+x) of it is visible.
- **Test tools.** The F3 simulator (`src/mini_golf/devtools/sim/`,
  `scripts/sim_run.py`) runs the robot scripts against a fake robot, camera,
  lidar and Nav2, with the arm, club and wrist label in the picture. It has no
  fake AMCL, and its shots don't roll or curve like R1's.
  `scripts/analyze_tracks.py` checks the tracks in robot logs.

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
    `base_diameter: 0.052`, `diameter_at_ball_height` (**0.086, measured in
    R1**), and `colour: white`. The pin is white with red bands.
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
- **R1 result (2026-12-03):** the test room's walls and the boxes appeared
  roughly where they were. The error wasn't measured, and it hasn't been run
  with the map on the course yet (R2 or R4).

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
    now takes the scan's angle increment and expects a fraction of the widest
    diameter at lidar height (`LIDAR_HEIGHT_FRACTION`; 0.917 since R1's
    measurement).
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
- **After R1:**
  - the simulated pin (`world.PIN_PROFILE`) matches the measured pin: 8.6 cm
    across at ball height, 11.1 cm at 17 cm;
  - the simulated club uses the measured `config/club.yaml` (it used the hand
    formula, 0.954 m out, so swings missed a ball placed for the real club);
  - the simulated person follows the new 20 cm placement in `measure_club.py`
    and `calibrate_swing.py` (it put the ball touching the club, so the sim's
    club fit came out 20 cm off). Both scripts give the right answers in the
    sim again.
- **Fake Nav2: built** (branch `gp-f3-fake-nav2`), `devtools/sim/fake_nav.py`.
  - `runner.run` swaps rclpy's `ActionClient` for `fake_nav.client_factory`:
    `NavigateToPose` gets a `FakeNavClient`, anything else the real class. So
    `goal.go_to` and the scripts run unchanged.
  - It plans with A* on a 5 cm grid round the walls, boxes and pin, keeping the
    base 0.32 m off them, and round the ball only if `/ball_obstacle` was
    published in the last second. The path is thinned to straight lines.
  - It drives at 0.3 m/s and 1 rad/s, only while the driver is in navigation
    mode (otherwise it aborts). It stops up to 8 cm / 7° off the goal, inside
    Nav2's tolerance, so N4 has real errors to correct. It aborts on a blocked
    or unreachable goal, and can be cancelled.
  - The world records `base touched ball` whenever the base overlaps the ball
    (and pushes it out): the rules don't allow it.
  - Tests: `tests/test_fake_nav.py` (round a box, a blocked and an unreachable
    goal, the ball avoided only when marked, straight paths, the contact
    event); `tests/test_sim.py` runs `go_to_goal.py` round a box, and catches
    driving through an unmarked ball.
- **Still to build (F3 full)**, needed from R2:
  - fake AMCL;
  - the robot's own body and club in the camera picture, including the white
    square that R1's detector mistook for the ball, and the body hiding the
    club's impact spot, so the P2 robot-body mask and N4's blind last move can
    be tested;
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
- **R1 result (2026-12-03):** the wrist follows the asked speed: across the
  calibration shots the speed at impact was within 1–3 % of the asked 1.0, 1.5,
  2.0 and 2.5 rad/s, and the club never slipped in the gripper. **Not
  recorded:** the 0.5, 3.0 and default-speed runs, and the top speed, so
  `MAX_DOWNSWING_SPEED` stays 3.0 until R2.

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
- **R1 result (2026-12-03): passed**, after fixing the heights on the robot
  (branch `r1-results`):
  - The URDF's grasp point was wrong for this: with lift 0.33 the gripper tip
    was 27 cm up and the club hit the floor. Measured with a tape:
    `robot_specs.GRIPPER_TIP_ABOVE_LIFT` = −0.06 m.
  - Swing: gripper tip 43 cm up (`SWING_TIP_HEIGHT`, lift 0.49); the club head
    is about 2 cm above the carpet (may change with the club).
  - Basket limit when tucking: tip at least 80 cm up (`TUCK_MIN_TIP_HEIGHT`,
    `arm.MIN_LIFT` 0.86).
  - The club clears the ball, base, basket and floor; the order is right.
  - The smallest safe tucked extension is about 0.17 m; `TUCK_EXTENSION` stays
    0.2 for now.
  - **Not checked:** `MIN_WRIST_PITCH` (stays −1.57).
  - New: `scripts/give_club.py` (`startup.hand_over_club`) to put the club in
    the gripper.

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
- **R1 result (2026-12-03): passed.** The robot's body hides a ball touching the
  club from the camera, so `measure_club.py` now has the ball placed 20 cm in
  front of the face (`--ahead`, default 0.2) and takes that off. Results
  (`config/club.yaml`):
  - the points lie on a line with slope about −1;
  - x ≈ −0.01 m at every extension; y from −0.58 m (extension 0.05) to −0.99 m
    (0.45);
  - at the swing's 0.2 m the head is **0.747 m** right of `base_link`, not the
    0.954 m the hand formula gives (the club reaches ~21 cm less);
  - face angle about 0 (the script measured 0.065 rad).

  The ball still goes ~28° left, but that is the club's arc, not the face (M4).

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
    - roll distance = **k × speed^p** (after R1; it was K × speed², from launch
      speed ∝ wrist speed and a roll of v0²/(2a), which didn't fit the robot);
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
- **R1 result (2026-12-03): runs, but the model needs work.**
  - The impact spot is hidden from the camera, so the script now guides the
    ball to 20 cm in front of it, then the person slides it back 20 cm
    (`--ahead`). The shot's start is the guided position minus 20 cm.
  - Ten attempts; only the last run (`20261203_164546`, 12 shots at 1.0, 1.5,
    2.0 and 2.5 rad/s) counts. Earlier runs had physical problems. Of its
    shots, 8 was lost (the camera took a white square on the robot for the
    ball) and 12 had a physical problem; both are left out.
  - `config/swing_calibration.yaml` is the fit of the other 10 (carpet): **K
    0.52, direction bias +28.5° (left) ± 3.8°, distance scatter 52 %,
    deceleration 0.10 m/s²**, speeds 1.0–2.5 rad/s.
  - Roll distances: about 1.1 m at 1.0 rad/s, 1.5–1.75 m at 1.5, 2.75–2.8 m at
    2.0, 2.2–2.65 m at 2.5 (the 2.5 shots were affected by a club problem that
    will be fixed before R2). Longest: 2.8 m.
  - The leftward bias is real: the club touches the ball when it's straight out
    and keeps pushing as it turns forward. It is the same at every speed, so a
    constant bias is fine.
  - **Follow-ups (before R2):**
    1. **Done (branch `gp-m4-distance-model`):** a better distance model.
       K·speed² under-predicted slow shots by about half (1.0 rad/s → 0.52 m
       predicted, 1.1 m real), which was most of the 52 % scatter. Compared on
       R1's 10 shots: K·speed² 52 %, `a + b·speed` 15 %, **k·speed^p 14 %**.
       The power law is used: it gives zero distance at zero speed, is easy to
       invert, and K·speed² is its p = 2 case.
       - `shot_model.fit_distance` fits k and p on the logs; p is kept within
         0.5–3, and stays 2 if the shots cover only one speed.
       - `ShotModel` has a `power` (files without one read as 2), and
         `config/swing_calibration.yaml` is refit with it: **1.13·speed^0.99**,
         scatter 14 %.
       - `calibrate_swing.py --fit-only CSV --skip 8 12` leaves out bad shots,
         so the refit can be repeated.
       - Tests: power recovered from synthetic shots, one speed keeps p = 2,
         clamping, old files, skipping.
    2. Treat the deceleration (0.10 m/s²) as doubtful: the tracks are noisy and
       carpet should be higher. Leave `tracker.DECEL` at 0.4 until R2 measures
       it again (G1 and the tracker's predicted rest depend on it).
    3. Re-calibrate in R2 after the club is fixed, with the robot-body mask
       (P2) in place.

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
- **R1 result (2026-12-03):** the picture is upright (`CAMERA_ROTATED_CCW`
  right); the look-at picture shows the ball at the cross; `--follow` kept up
  with every speed the robot's shots reach. **Not measured:** the angle error.
  The club's impact spot can't be looked at: the robot's body hides it (use a
  point 20 cm in front of it).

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
- **R1 result (2026-12-03): needs work.**
  - In open floor the ball was found and fairly accurate. It was only lost
    behind obstacles or in front of bright white objects. The error, spread and
    furthest range weren't measured.
  - **A ball touching the pin was never identified**, even with `--pin` (the
    camera could see it; the detector didn't pick it out). The pin is
    wider at ball height than the 7 cm assumed (8.6 cm, now in `course.yaml`),
    which may be part of the cause. Don't count on it: P5 no longer needs it.
  - **A white square on the robot was taken for the ball**, which made the
    tracker lose shots (P4, M4).
- **Follow-ups (before R2):**
  1. **Done (branch `gp-p2-robot-body-mask`): the robot-body mask.**
     - What R1 showed: `debug_color.png` has a white label on the wrist (the
       URDF has ArUco markers there: `link_aruco_top_wrist`,
       `link_aruco_inner_wrist`). The false track points lay on the floor
       beyond the arm and club, so the label's colour pixels picked up the
       floor's depth (the depth and colour sensors are offset) and passed the
       "ball-sized and on the floor" checks. A check on where a detection
       lands can't catch that, so the mask works in the image.
     - `perception/robot_body.py` (pure): the body as capsules in `base_link`
       — the arm, wrist, gripper and the ArUco markers from TF (the real
       links, so whatever the wrist pitch is), and the club from the measured
       club model turned by the wrist yaw — projected into the colour image
       (`body_mask`). Generous radii (5–7 cm, club head 6 cm, plus 3 px).
     - `ball_detector.detect_ball(..., body=True)` (the default,
       `ROBOT_BODY_MASK`) clears those pixels before looking for blobs, and
       rejects a detection under the base (within 0.22 m of `base_link`). Arm
       frames TF doesn't have are skipped (and not asked for again). It adds
       about 1.6 ms per frame.
     - `save_debug_images` (so `run_detection.py`) also writes
       `debug_body.png`, the picture with the mask tinted red, to check on the
       robot.
     - The simulator draws the arm, gripper and club (dark, hiding what's
       behind) and a white wrist label whose depth shows what is behind the
       arm. Without the mask the sim reproduces R1: the label is a ball on the
       floor ~0.65 m right of the robot, and calibration placement never
       settles; with it, calibration, tracking, `measure_club` and a ball
       touching the pin all work.
     - Tests (`tests/test_robot_body.py`): club head geometry, capsules,
       projection, the base check; in the sim picture, the label is a false
       ball without the mask and ignored with it, a real ball is still found,
       and a ball 20 cm in front of the club isn't masked.
     - **R2:** look at `debug_body.png` with the club lowered and adjust
       `robot_body.PARTS` radii if needed.
     - Note: R1's heights only fit if the gripper points down; the URDF's level
       gripper would put its tip 11 cm above the lift value, not 6 cm below.
       Nothing commands the wrist pitch, so the mask takes the gripper from TF
       rather than assuming either.
  2. Retry the ball touching the pin in R2 with the new pin width; if it is
     still never found, drop it from the R2 checks.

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
- **R1 result (2026-12-03):** the pin was always found within 3.5 m. Measured:
  8.6 cm across at ball height (`course.yaml`), 11.1 cm at the lidar's 17 cm
  (`LIDAR_HEIGHT_FRACTION` 0.917). **Not tested:** the readings' spread and a
  white box near the pin (R2). The push test was skipped: the pin is heavy
  enough that the robot's shots never move it, so P5 doesn't use pin movement.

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
- **R1 result (2026-12-03): works, with problems.**
  - By hand: kept up with rolls faster than the robot's shots; behind a box it
    reported `LOST` with a sensible predicted rest (error not measured). The
    stop-point error wasn't measured.
  - Swings (M4): stops were found, but lost tracks came from locking onto the
    robot's white square (P2). Detections jump 10–40 cm between frames while the
    ball rolls (it settles once the ball stops). The first sighting is 0.6–1.4 m
    from the start (the blind spot while the downswing finishes).
- **Follow-ups (before R2):** the robot-body mask (P2, done); keep `DECEL` at
  0.4 (M4 follow-up 2); and the jumpy detections, **done** (branch
  `gp-p4-track-noise`):
  - R1's tracks (the last run's 10 good shots, 549 points against a running
    median): the jumps are mostly **across** the line of sight (5.7 cm rms,
    against 3.4 cm along it), larger while the ball moves (5.0 cm against
    2.9 cm when still), and not tied to which way it turns (correlation 0.09).
    That points at the head moving while a frame is taken, not a fixed camera
    delay or depth at the ball's edge. R1 didn't log the head, so it can't be
    settled from these logs.
  - Points were timed by when they were processed, not when the image was
    taken: now `image_time` (now minus the image's age by its stamp).
  - Each detection carries its own noise, `detection_sigma` = `POS_SIGMA` +
    `HEAD_MOTION_SIGMA` (0.05, a guess) × head speed (rad/s, from
    `/joint_states`) × range, used by the filter's update and gate. A new filter
    also starts with its first detection's noise. That was a bug: a jumpy
    first detection with the normal 2 cm gave the filter a large sideways
    speed.
  - In a test with R1-like 25 cm jumps while moving and the ball lost at
    1.2 m, the predicted rest is now 0.24 m off (median of 20) instead of
    5.9 m.
  - `Track.head` logs each point's (t, pan, tilt, pan speed, tilt speed,
    sigma), saved in the game log. **R2:** compare the jumps with the head
    speed in those logs and tune `HEAD_MOTION_SIGMA` (or, if the jumps don't
    follow the head, look elsewhere).
  - The fake robot's head speed is almost always 0 in the logs, so the sim
    doesn't exercise the extra noise; the unit tests do.
  - **The analysis tool** (branch `gp-track-analysis`):
    `devtools/track_analysis.py` and `scripts/analyze_tracks.py [paths]
    [--skip S] [--each] [--plot PNG]` read game logs (or track CSVs) and
    report each point's distance from a running median of 7, along and
    across the line of sight (from the logged robot pose), moving against
    still, and, with `Track.head`, by head speed. It fits per-axis variance =
    s0² + (k × head speed × range)² and suggests `HEAD_MOTION_SIGMA` = k, or
    says the jumps don't follow the head (correlation with head speed, ball
    moving, under 0.2). On R1's last run (shots 8 and 12 skipped) it gives the
    numbers above (549 points, 3.4 / 5.7 cm) and says there's no head data.
    Tests: `tests/test_track_analysis.py` (recovers k from synthetic tracks
    within 25 %; noise that ignores the head is reported as such; along
    against across; loading logs and CSVs; the script and its plot).

#### P5. Hit judgement

- **Redesigned after R1.** The pin never moves when the robot's shots hit it,
  and the camera never detects a ball touching the pin. So there is no pin
  before/after check, and "ball detected at the pin" can't be relied on as the
  evidence (if P2 later identifies it there, use it as extra evidence for a
  hit).
- **Built** (branch `gp-p5-hit-judgement`): `game/hit.py`.
  - `judge(track, target, shape, found_after=None)` (pure) returns
    `Judgement(result, reason, closest)`, result `hit` / `miss` / `unsure`.
    `found_after` is where a look after the track found the ball (or None).
  - The track's points are first smoothed (running median of 3), so one of
    R1's 10–40 cm jumps landing on the pin isn't a hit.
  - **HIT** if any of these:
    - the smoothed path passes within `hit_distance` of the pin's axis (pin
      radius at ball height 4.3 cm + ball radius 2.1 cm + 1 cm = 7.4 cm);
    - it turns by more than 35° within 15 cm of the pin (comparing 4 cm
      either side): a bounce off it;
    - it was lost within 15 cm of the pin heading into it, and the look
      afterwards didn't find it anywhere (most likely touching the pin, where
      the detector didn't pick it out in R1);
    - it is seen at rest within `hit_distance`.
  - **MISS** if it is seen at rest (stopped, or found afterwards) more than
    12 cm beyond touching, and none of the above.
  - **UNSURE** otherwise, for example stopped just short of the pin, or lost
    far from it and not found.
  - `look_after(node, track, target, frame, exclude)`: if the track didn't
    see the ball stop, look where it should have stopped, where it was last
    seen, and at the pin (P6's search from a hint will replace this).
  - `check_hit(node, track, target, shape, frame, exclude, ask=True)`:
    `look_after` if needed, `judge`, and on `unsure` ask the person (F4, y/n).
  - `scripts/run_hit_check.py --pin X Y [--rolls N] [--no-ask]`: finds the pin
    (P3), then per roll: the person puts the ball ~1 m short of the pin and
    rolls it; it tracks (P4, the pin's pixels excluded), judges, then asks
    what really happened and keeps score (right, wrong, false hits, unsure).
    Logged as a game (`hit_check`).
- **Offline test** (done):
  - `tests/test_hit.py`: into the pin and back; 5 cm beyond touching; one wild
    point on the pin (not a hit); a glancing 50° turn; a gentle curve far
    away; lost at the pin heading in (hit) and the same but found far away
    (miss); lost heading away and lost far away (unsure); at rest touching or
    close; R1-like jumpy tracks into and past the pin; stopping just short
    (unsure); asking the person.
  - In the sim (`--scenario hit_check`, also in `tests/test_sim.py`): 4 of 4
    right (straight at the pin, 6 cm past its edge, well past, too slow).
- **Robot test (R2):** `scripts/run_hit_check.py --pin X Y`. Roll the ball by
  hand: into the pin, just past it (about 5 cm from its edge), and well past
  it, several times each. **Pass:** right in most cases, no false hits. Note
  how often it is unsure, and why (the log has the reason and the closest
  approach), to tune the distances at the top of `hit.py`.

#### P6. Ball search from a hint

- **Built** (branch `gp-p6-search-hint`), in `perception/ball_search.py`:
  - `Hint(rest, last_seen, spread)`; `hint_from_track(track)`: the
    tracker's predicted rest and last sighting, with a spread of 0.3 m per m
    the ball rolled out of sight (at least 0.3 m).
  - `search_points(hint)`: the predicted rest, half way back to the last
    sighting (if it's further than the spread), then 6 points on a ring of the
    spread's radius. `visible(robot, point, grid)`: within 3.5 m and a clear
    line of sight on the obstacle map.
  - `find_ball_from_hint(node, hint, frame, exclude=(), grid=None, drive=True,
    sweep=True, ask=True, base_turns=None)` returns `SearchResult(ball, how,
    looked, drove)`:
    1. look at each visible search point (3 frames, all must agree; the pin's
       pixels excluded);
    2. if **none** was visible and driving is allowed: a viewing spot from N3
       (straight-line spots only when driving on odometry), drive there (Nav2
       with the hint marked as the ball, or odometry round it), look again;
    3. the full sweep (`scan_for_ball`, up to `base_turns` turns);
    4. ask for help (F4), then sweep once more.
  - The obstacle map is built from a few lidar scans on the spot
    (`obstacle_grid`), plus the map's walls on the course.
  - `scan_for_ball(node, base_turns=None, exclude=())`: `MAX_BASE_TURNS` is now
    3 (a full circle), and it can leave out the pin's pixels.
  - P5's `hit.look_after` now uses this search, without driving or turning the
    base (the robot watches the pin), with the full head sweep.
  - `FALLBACK_BALL_DISTANCE` is no longer used by the game (G5 searches or
    asks instead of guessing).
  - `scripts/run_search.py --hint X Y [--last X Y] [--spread S] [--no-drive]
    [--no-sweep] [--no-ask] [--driver nav2|odom_drive] [--pin X Y]`; logged as a
    game (`search`).
- **Offline test** (done):
  - `tests/test_ball_search.py`: the hint's spread; the search points' order;
    visibility by range and line of sight. `tests/test_viewpoint.py`: the
    straight-path option.
  - In the sim (also `tests/test_sim.py`): behind a box (`search_hidden`)
    found from a viewing spot, with Nav2 and with odometry; in the open
    (`search_open`), found at the hint, or by the sweep when the hint is
    wrong; no ball at all: help asked, the person puts it in view, found.
- **Robot test (R2):** `scripts/run_search.py --hint X Y`. Put the ball near
  the hint (`how: hint`), away from it (`how: sweep`), and behind a box with the
  hint there (`how: viewpoint`). **Pass:** found quickly near the hint; found
  after moving when hidden; the drive never touches the box or the ball.

### N: Navigation

#### N1. Nav2 in the test room

- **Why:** in the test room `odom_drive` has no obstacle avoidance, but the
  test room must also handle obstacles.
- **Built** (branch `gp-n1-test-room-nav2`):
  - `mini_golf_nav.launch.py use_map:=false`: no `map_server`, AMCL or the
    keepout servers; a static identity `map` -> `odom` transform
    (`static_transform_publisher`, node `map_to_odom`), so goals and
    costmaps in `map` are in odometry; params from
    `paths.for_test_room()`.
  - `paths.test_room_changes(params)`: the global costmap drops its static
    layer and becomes a 20 x 20 m rolling window (unknown space free); both
    costmaps drop the keepout filter. Same planner, controller, obstacle layer
    (lidar + `/ball_obstacle`) and inflation as on the course.
  - `config/course.yaml test_room_driver: odom_drive | nav2` (default
    `odom_drive` until R2 shows Nav2 works there), `course.TEST_ROOM_DRIVER`
    and `course.uses_nav2()`. `shot.line_up` (and N2's drive) use Nav2 when
    `uses_nav2()`, with odom positions as map goals.
  - The game log records the driver.
- **Offline test** (done, `tests/test_test_room_nav.py`): the params rewrite on
  the real `config/nav2_params.yaml` (no static layer or keepout, rolling, the
  ball still an obstacle source) and its temp file; `uses_nav2`; the launch
  file evaluated (nothing started) with `use_map:=true` (AMCL, keepout, no
  static map -> odom) and `use_map:=false` (the reverse, Nav2 nodes still
  there). Not run against real Nav2 offline: there is no lidar to fill the
  rolling costmap; the fake Nav2 (F3) stands in for the game logic.
- **Robot test (R2):** launch with `use_map:=false`, set `test_room_driver:
  nav2`, and run `go_to_goal.py X Y YAW` (odom) round a box. **Pass:** plans
  round the box and reaches the goal. If it fails, keep `odom_drive`.

#### N2. Staging pose and rough drive

- **Built** (branch `gp-n2-n4-n5-approach`, with N4 and N5), in `game/shot.py`:
  - `shot_pose_for(ball, direction, head_xy, bias)` and `shot_pose(ball,
    target)`: the club head on the ball, the robot facing **the shot direction
    minus the swing's bias** (`shot_model.MODEL.direction_bias`, ~28° from R1),
    so the ball, leaving that far left of the heading, goes where it should.
    Before this the robot faced the target. `run_line_up.py` now reports how
    far the shot would be off the target.
  - `staging_pose(pose, backoff=0.5)` (0.5 m rather than 0.4, so the ball is
    well in view ahead and to the right after Nav2's ±0.15 m) and
    `pre_impact_pose(pose, 0.2)`: back along the heading.
  - `staging_problem(grid, pose, ball)`: the staging pose must be off the ball
    and, given an obstacle grid, free of obstacles (G2 will check the rest).
  - `drive_to_staging(node, ball, pose, grid=None)`: Nav2 with the ball marked
    on `/ball_obstacle` when `course.uses_nav2()` (N1), else `odom_drive`
    round it; both tuck the club first. Returns `(ok, reason)`. (Trying a
    different shot on failure is G3/G4's job.)
- **Offline test:** `tests/test_geometry.py` (the bias, the default from the
  calibration, the poses back along the heading, the staging problems); in the
  sim, `run_approach.py` with both drivers (the fake Nav2 goes round the
  marked ball; no `base touched ball`).
- **Robot test (R2):** part of `run_approach.py` (N4).

#### N3. Viewing-spot selection

- **Built** (branch `gp-n3-viewpoint`): `navigation/viewpoint.py`, pure logic.
  - `choose_viewpoint(grid, point, robot_pose, last_seen=None)` returns a
    `Viewpoint(x, y, yaw, range, score, reason)` facing the point, or None
    (then ask for help). `point` is where the ball should be (the tracker's
    predicted rest); `grid` is F2's `ObstacleGrid`.
  - A spot must be:
    - free for the base (robot radius 0.27 m + 0.1 m);
    - reachable: in the same free area as the robot (a flood fill of where
      the base fits; skipped if the robot's own cell doesn't fit);
    - 1.0–2.5 m from the point;
    - with a clear line of sight on the grid, ending 5 cm short of the point
      (the ball may lie against a wall). Every obstacle is at least as tall
      as the lidar and the map doesn't know how tall, so any obstacle on the
      line blocks it.
  - If the robot's own pose works, it stays. Otherwise candidates on rings
    round the point (every 0.25 m and 10°) are scored: 1.0 per m driven, 0.5
    per m from the last-seen point (a reference, as agreed), and 1.5 per m away
    from 1.5 m range (a sure view is worth a slightly longer drive).
- **Offline test** (done, `tests/test_viewpoint.py`): already in view (stays);
  too far (drives towards it, stops near 1.5 m); behind a box (sees round
  it); in a corner; the last-seen point picks the side; a closed pen and an
  unreachable far side (None); the robot squeezed against a wall; on a grid
  built from the simulated lidar (only the box's near face), the spot sees
  round the real box; under 1 s.
- **Robot test:** with P6 in R2 (`run_search.py --hint`, behind a box).
- Since P6: `choose_viewpoint(..., straight_path=True)` only offers spots the
  base can drive to in a straight line (odometry driving has no planner).

#### N4. Precise camera-based approach

- **Why:** Nav2 stops within 15 cm and 14°. The pin needs about ±1° and a
  couple of cm.
- **Built** (branch `gp-n2-n4-n5-approach`): `navigation/approach.py`.
  - The robot's body hides the club's impact spot from the camera (R1), so the
    robot lines up with the ball `PRE_IMPACT_AHEAD` (0.2 m) in front (+x) of
    the club head, then drives that far straight forward on odometry (the
    blind move).
  - **Pure part:** `plan_correction(ball_base, yaw_error, extension,
    club_model)` returns the next `Correction`, in this order:
    1. `rotate` (clamped to 30°) while the heading is more than 0.5° off;
    2. `extend` to the extension that puts the club head level with the ball
       out to the side, if it is within `SWING_EXTENSION_RANGE` (0.10–0.45 m);
       otherwise `sidestep` (turn 90°, drive, turn back) so the ball is at the
       middle of the range;
    3. `translate` (clamped to 0.3 m) while the ball is more than 1 cm from
       0.2 m in front of the club head;
    4. `done`, or `fail` if the ball is within `MIN_BASE_TO_BALL` (0.45 m) of
       `base_link` or a sidestep would bring it there.
  - **ROS part:** `align(node, shot_yaw, frame, ball_hint)`: position mode;
    tucks the club first if it isn't (a stowed arm is low over the basket);
    turns the world-frame shot heading into an odometry heading once; then up
    to 12 rounds of: look at the ball, `measure_ball` in `base_link` (5
    frames), `plan_correction`, apply it (`rotate_mobile_base` /
    `translate_mobile_base` through `move_to_pose`, or `arm.move` for the
    extension, the club staying tucked). When done, the blind move, with the
    odometry before and after. Returns an `AlignResult` (the last look, its
    errors, the extension, the blind move asked and measured).
  - `swing.swing(..., extension=)`: the swing uses the extension N4 chose (it
    doesn't pull the arm back in first if it's otherwise tucked).
  - `scripts/run_approach.py [--ball X Y] [--target X Y] [--check] [--show]
    [--driver nav2|odom_drive] [--no-blind] [--swing S]`: the straight shot's
    pose, N2, N4, and the result logged (`Lined up in N looks: ...`) and in a
    game log (`approach`). `--show` lowers the club at the backswing side and
    turns it slowly to 6 cm behind the ball (not 3 cm: N4's tolerance plus the
    blind move could close a smaller gap) for a tape check, then raises and
    tucks. `--swing S` swings with N5 plugged in (for the sim and R3; R2 only
    lines up).
  - `final_approach.py` (off) is left as it is; N4 replaces it in the game.
- **Offline test** (done):
  - `tests/test_approach.py`: each correction (heading first and clamped, the
    extension, sidesteps either way, translate, done, fail); from 40 random
    starts up to 20 cm and 15° off (worse than Nav2), with 5 mm measurement
    noise and moves up to 2 % off, it always converges: the club head ends
    within 2 cm of the ball and the heading within 0.6°, the base never
    within 0.45 m of the ball, the extension in range.
  - In the sim (`tests/test_sim.py`, scenarios `approach` and `arc_box`):
    lined up with the fake Nav2 and `--show` (no contact with the ball);
    lined up then `--swing 2.0` (the pre-swing check ok, the ball hit); a box
    in the follow-through (the swing called off, the ball untouched). The club
    head ended 0.5 cm from the true ball.
- **Robot test (R2):** `scripts/run_approach.py` from three different
  approach angles, with `--show` (tape: the club face level with the middle of
  the ball and ~6 cm behind it) and `--check`.
  - **Pass:** lined up every time; the tape agrees within ~1–2 cm.
  - Also note: whether extensions near 0.10 m keep the club's arc clear of the
    base (`SWING_EXTENSION_RANGE`), and how many looks it takes.

- **R2 result (2026-12-05): failed, then fixed offline** (branch
  `gp-approach-fixes`). The stance refusals (a box in the swing path) worked.
  What went wrong (the ball at about (1.5, −0.7), the pin at the target (2.5, 0)):
  - with Nav2 and the ball found by the camera: after staging, the corrections
    went after "a ball far away", then back towards the real one, endlessly
    (stopped with Ctrl-C);
  - with odometry: the first look found something on the left, (1.02, 0.82),
    the robot drove to its staging pose, and "ball not seen";
  - with `--ball 1.5 -1.0` (30 cm off): `--ball` was trusted, so the staging
    pose and the spot marked for Nav2 were for the wrong place, and the robot
    drove over the real ball during staging; a look then took something 2 m
    away for the ball;
  - one run "saw" a ball 0.32 m behind `base_link`, under the base's back.

  The detector takes the first blob that passes its checks, so anything white
  and ball-sized on the floor can win, and the approach trusted every look and
  every `--ball`. Fixes:
  - `ball_detector.detect_balls` (every candidate), `detect_ball(near=,
    near_radius=)` (the one nearest where the ball should be),
    `measure_ball(near=, ...)`, and `ball_candidates()` (the ball-like things
    in view over several frames);
  - `run_approach.py` finds the pin first (camera and lidar) and ignores it
    (`--no-pin`); checks the ball with the camera before moving (with
    `--ball`, the nearest within 40 cm, else it stops); without `--ball`,
    stops and lists them if several ball-like things are in view;
  - `approach.align(..., exclude=)`: every look ignores the pin and takes only
    a ball within 40 cm of the hint (first look) or 15 cm of where the last
    look and the moves since put it; otherwise it stops ("the ball isn't where
    it should be") instead of chasing; translations and sidesteps are refused
    if the base would pass within 0.45 m of the ball anywhere along them
    (`path_clearance`); the moves may not take the base more than 0.8 m from
    where the approach started; every look and correction is kept in
    `AlignResult.steps` (in the game log);
  - `robot_body.in_base` also rejects detections inside a box covering the
    base's footprint (`BASE_BOX`, reaching 0.42 m behind `base_link`);
  - the simulator has white floor decoys (`World(decoys=)`), and scenarios
    `approach_r2` (R2's layout: the ball, the pin, two scraps where R2's false
    balls were) and `approach_pin`. In them: with the pin in view it lines up;
    with the scraps and no `--ball` it stops and lists them; with `--ball 1.5
    -1.0` it finds the real ball 30 cm away, lines up on it and never touches
    it. Tests: `tests/test_approach_fixes.py`, `tests/test_sim.py`.

#### N5. Pre-swing check

- **Built** (branch `gp-n2-n4-n5-approach`): `game/preswing.py`.
  - The camera can't see the ball at the club head, so `check(result,
    club_model, lidar_points_base, from_yaw, to_yaw, club_yaw)` (pure) returns
    the problems ([] = go):
    - the ball was more than 2 cm off at N4's last look;
    - the blind move's odometry differs from what was asked by more than 1 cm;
    - no scan;
    - lidar returns in the area the club sweeps: from the wrist yaw axis,
      within the club's reach + 0.1 m (but not within 0.1 m: the arm), between
      the backswing and follow-through angles ± 15°; returns within 10° of the
      club's angle now (the lowered club itself) are ignored. The lidar (17 cm)
      sees every obstacle but not the ball.
  - `make_check(node, result)`: the function for `swing.swing(check=...)`,
    which calls it with the club lowered at the backswing. It reads
    `/scan_filtered` in `base_link`, logs the problems, and returns False to
    call the swing off.
- **Offline test** (done): `tests/test_approach.py` (all fine; the ball off; a
  bad blind move; no scan; not lined up; a box in the follow-through; beyond
  the reach or past the follow-through; the lowered club ignored;
  `make_check`); the sim's `arc_box` run.
- **Robot test (R2):** `run_approach.py --check`. Put a box in the swing arc:
  refused. Clear: ok. (Moving the ball can't be caught after the blind move:
  the camera can't see it there.)

#### N6. Localization re-check between strokes

- **Build:** call `localization.check()` at the start of each stroke on the
  course. If it fails, ask for help (F4): "set 2D Pose Estimate and press
  Enter".
- **Built:** `game/play.py` `_localized`: before the first stroke and every
  later one on the course (`use_map: true`); each check is a `localization`
  event in the record. Not localized: ask once for the 2D Pose Estimate, check
  again, stop (`not localized`) if it still fails (or at once with `--no-ask`).
  `check_localization.py` now runs on a HelloNode (`run_node`), like the
  other scripts, so it works in the simulator too.
- **Offline test** (done): the fake AMCL (`devtools/sim/fake_amcl.py`,
  `sim_run.py --course`). `check_localization.py` passes, and fails with the
  estimate 0.8 m off (12% of lidar points on walls). `course_wrong_start`:
  asked, set, played. `course_lost`: lost during stroke 1's drive (that
  stroke stops: the ball isn't where it should be), found before stroke 2
  (16%), the pose set again, the game goes on to a hit; without a person it
  stops `not localized`.
- **Robot test:** R6 games on the course.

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
- **Robot test:** compare with logged real shots (F5) from R2/R3, then tune
  `e` and the deceleration. R1's calibration gives 0.10 m/s², which looks too
  low for carpet (M4 follow-up 2); check it against R1's tracks before using it
  for planning. The real ball curves a little left after the hit (the club's
  arc); the model rolls it straight along the mean direction, which is close
  enough at first.

#### G2. Playability, stance and swing arc checks, distance-to-pin field

- **Built** (branch `gp-g2-feasibility`): `game/feasibility.py`, pure logic, on
  F2's `ObstacleGrid`.
  - `stance(grid, ball, direction, extension=None)` returns `Stance(ok, pose,
    problems)`. The pose is `shot.shot_pose_for` (facing the direction minus
    the 28° bias, the measured club head on the ball). It's ok if:
    - the base fits (0.27 + 0.05 m) at the shot, pre-impact and staging poses,
      and the line from staging to shot pose is clear (N4 drives it);
    - nothing is within 3 cm of the club's sweep: round the wrist yaw axis,
      out to the reach + `CLUB_TOE` (0.05 m: the putter head reaches past the
      ball's centre; **a guess, measure in R2**), from the backswing to the
      follow-through.
  - `playable(grid, ball)` returns `Playability(ok, directions, why)`: the
    directions (of 36) with an ok stance and a free run of 0.3 m for the ball
    (not straight into a wall), or why not (counted by reason).
  - `distance_field(grid, target)` returns a `DistanceField`;
    `value(x, y)` is the shortest ball path (m, keeping the ball's radius off
    obstacles; 8-connected Dijkstra with SciPy) to touching the target, inf if
    it can't get there. About 0.2 s for the test room's 20 × 20 m grid.
  - `scripts/run_approach.py` checks the straight shot's stance on the lidar
    map before driving, and stops with the reasons if it fails
    (`--no-stance-check` skips it). The obstacle map comes from
    `ball_search.obstacle_grid`; `shot.drive_to_staging` gets it too.
- **Offline test** (done, `tests/test_feasibility.py`): open floor (ok, all
  36 directions); a box in the swing arc and one at the staging pose; a ball
  3 cm from a wall: nothing within 60° of straight away from the wall, fewer
  than a third of the directions (the club's toe would hit the wall; in
  practice 1 of 36); a corner pocket isn't playable; a ball inside an
  obstacle; the distance field goes round a wall's end (and matches the path
  over it), beside the pin ≈ the straight distance, a closed pen is inf;
  speed. In the sim: `run_approach.py` in `arc_box` stops at the stance
  check without driving; `approach` passes it.
- **Robot:** through `run_approach.py` in R2 (a box near the ball: the stance
  check should refuse before driving). Measure the putter head's length for
  `CLUB_TOE`.

#### G3. Shot selection

- **Built** (merged into `golf-planning` 2026-12-07):
  `game/shot_planner.py`, pure logic.
  - `plan_shot(grid, ball, target, model=MODEL, target_radius=pin)` returns a
    `Plan(best, top, reason, evaluated, seconds)`; each `Candidate` has the
    direction (where the ball should go), the speed, `p_hit`, the score, the
    misses' mean value, the simulated rest points, the stance
    (`feasibility.stance`: the robot's pose, facing the direction minus the
    bias) and the mean rest.
  - Two maps: the lidar's, with the pin as an obstacle, for the robot's
    stance; and a copy with the pin left out (`ignore_disc`, 9 cm), for the
    ball, which treats the pin as the target (`ball_model.simulate`).
  - Directions every 5° round the ball (and the direct line) with an ok
    stance and a 0.3 m free run; speeds: 6 across the calibrated range, plus
    on the direct line the speed that rolls to the pin + 0.4 m.
  - Each candidate: 16 noisy launches (the calibration's distance and
    direction scatter; the direction noise is round the shot direction, since
    the stance allowed for the bias). Score = P(hit) × 6 m + the misses' mean
    value: −(distance to the pin by ball path), −1 m if the rest is within
    15 cm of an obstacle, −10 m if the pin can't be reached from there.
  - The best 4 (at least 10° apart) are refined: ±4° in 1° steps, three
    speeds, 48 launches each. The top 5 (at least 6° apart, so a fallback is a
    different shot) are returned.
  - No direction with an ok stance: `best` is None, "the ball is stuck" (ask
    for help).
  - `describe(c, ball, target)` and `draw(grid, ball, target, plan)` for logs.
  - `scripts/plan_shot.py --ball X Y --target X Y [--box ...] [--room ...]
    [--grid DIR]` runs it offline (a saved run's `obstacles.npz` works),
    prints the top 5 and the stance, and saves a picture.
- **Offline test** (done, `tests/test_shot_planner.py`, with R2's calibration):
  - open floor, 1.2 m: straight at the pin (within 3°), P(hit) over 50 %
    (about 77 %), the speed reaches the pin, under 10 s (under 1 s);
  - a pin 4 m away (beyond the 1.8 m longest roll): a lay-up most of the way;
  - a box in the way: played round it (35° off), ending closer by ball path,
    never in the box; the fallbacks include going round the other side;
  - a ball 5 cm from a wall is stuck: the 27 cm putter head's toe would hit the
    wall in every direction, so the robot must ask for help; 40 cm from the
    wall it plays away from it;
  - the chosen shot's rest is playable; the same seed gives the same plan;
    the top candidates are distinct and sorted.
- **Not done yet:** bank shots only come out of the search when the roll is
  long enough (R2's 1.8 m rarely is); the ball model's restitution (0.6) is
  untuned. Use in the game: G4.
- **Robot test:** through G4 (`run_stroke.py`) in R4.

#### G4. One stroke end to end

- **Built** (merged into `golf-planning` 2026-12-07): `game/stroke.py`.
  - `play_stroke(node, target, frame, rec, hint=None, given_ball=None,
    ask=True, swing_shot=True)` returns a `StrokeResult(result, ball, hint,
    reason)`; result is `hit`, `miss`, `unsure`, `stuck`, `not found`,
    `failed` or (dry run) `lined up`; `ball` and `hint` are for the next
    stroke.
  - The steps:
    1. the pin (`locate_pin`: camera and lidar near the target), excluded from
       then on;
    2. the ball: from the last stroke's hint (P6, which can drive to a
       viewing spot and ask), or the one ball-like thing in view
       (`find_ball_in_view`, which refuses if there are several), or near a
       rough position a person gave;
    3. the shot (G3) on the lidar's obstacle map; none = stuck (ask for
       help);
    4. the drive to the best shot's staging pose (N2), falling back to the
       next shots if it fails;
    5. the precise approach (N4) to that shot's heading;
    4b. (after R3) the ball re-measured from the staging pose
       (`remeasure_ball`) and the shot re-aimed (`reaim`: a shot at the pin
       keeps its offset from the line to the pin, from the true ball, with the
       speed changed for the new distance; a lay-up aims at the same landing
       point); re-planned if the ball moved more than 25 cm or the re-aimed
       stance is blocked;
    6. the swing at the shot's speed and N4's extension, with the pre-swing
       check (N5), the head aimed along the shot before the downswing, and the
       ball tracked (P4, with the calibration's deceleration);
    7. the judgement (P5; it asks when unsure, if `ask`).

    The club is tucked at the end, whatever happened.
  - Every step goes into the stroke's record: the pin, the ball and the
    candidates, the plan's top 5 and its picture, each staging try, every look
    of the approach (pictures), the swing's motion, the track, the judgement.
  - `locate_pin`, `find_ball_in_view`, `picture`, `look_logger` are shared with
    `run_approach.py` (moved here from it).
  - `scripts/run_stroke.py --target X Y [--ball X Y | --hint X Y] [--dry-run]
    [--no-ask] [--driver]`: one stroke, logged like `run_approach.py`
    (`log.txt`, `trace.csv`, pictures, Ctrl-C).
  - **The simulator's shots now follow the calibration**
    (`World.use_calibrated_swing`, scenarios `stroke_*`): the distance for the
    wrist speed, the bias left of the heading, the scatter and the
    deceleration of `config/swing_calibration.yaml` (R2's). The simulated
    person answers "did the ball touch the pin?" truthfully.
- **Offline test** (done, `tests/test_sim.py`): in the open (1.2 m) a full
  stroke lines up, swings, tracks and judges, and the judgement matches
  whether the ball really touched the pin (it was a hit); round a box: a lay-up
  that ends closer (0.74 m from the pin, the plan said ~0.70); a dry run lines
  up without swinging; a ball against a wall is reported stuck. Also run by
  hand: a pin 3.3 m away (a lay-up, 1.7 m short), and a second stroke from the
  first one's hint (found by the search, 0.44 m from the pin).
- **Robot test (R4):** `run_stroke.py` in the open (1–1.5 m), then with a box,
  then from a hint; check the logs (`output/games/<time>_stroke/`).

#### G5. Game loop

- **Built** (branch `gp-g5-game`): `game/play.py`.
  - `play_game(node, rec, target=None, given_ball=None, hint=None, ask=True,
    max_strokes=None, startup=False, one_stroke=False)` returns a
    `GameResult(result, strokes, help, reason)`; result is `hit`, `stopped`
    or `max strokes`.
  - Setup: `goal.setup`, the localization check on the course (asks once
    for the 2D Pose Estimate, then stops `not localized`), the pin from
    `course.yaml` unless given, the camera, then a tuck (or, with
    `startup=True`, `manipulation/startup.run`, which opens the claw for the
    club: the usual flow is `give_club.py` first).
  - Loop: `stroke.play_stroke`, with the first stroke's `given_ball` / hint
    and each later one's hint from the last track. `next_step(result, hint,
    fails, ask)` (pure, unit tested) decides:
    - hit: done;
    - miss / unsure: the next stroke from the hint;
    - stuck: the next stroke looks in view (`play_stroke` has asked the person
      to move the ball);
    - not found: ask the person to put it in view;
    - failed: retry, ask for help after `MAX_FAILS` (2) in a row, stop at
      `GIVE_UP_FAILS` (3);
    - with `ask=False`, anything that needs a person stops the game.
  - Localization re-checked before every stroke after the first (course).
  - Typing `s` at a help prompt stops the game.
  - End: tuck, `Game over: RESULT after N stroke(s) (why)`; each stroke's
    outcome and the decision are `after stroke` events in the record
    (`output/games/<time>_game/`), with everything `play_stroke` logs.
  - `scripts/play.py [--target X Y] [--ball X Y] [--hint X Y]
    [--one-stroke] [--max-strokes N] [--no-ask] [--startup] [--driver D]`.
  - Found while testing it: after the staging drive the driver is still in
    navigation mode, where head moves are ignored, so the re-measure looked
    wherever the head already pointed (the sim's first game failed its first
    stroke). `stroke.remeasure_ball` now switches to position mode first
    (`run_approach.py` uses it too).
- **Offline test** (done): `tests/test_play.py` (every `next_step` case);
  sim games (`tests/test_sim.py`): `stroke_far` (pin 3.3 m away) plays a
  lay-up then a hit, and the game never claims a false hit; `--one-stroke`
  stops after one.
- **Not done yet:** the localization re-check (N6) is untested offline (no
  fake AMCL). A ball at rest a few cm from the pin is stuck (any swing would
  hit the pin), so the person is asked; after an UNSURE that is usually a hit
  they confirm.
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
Before R2 (all done):        R1 follow-ups: P2 robot-body mask, M4 distance model, P4
                             tracking noise; F3 fake Nav2 and the robot body in the image;
                             N1, N2, N3, N4 (with the blind last move), N5, P5 (track-based),
                             P6; G2 (stance checks in run_approach.py); the track analysis
                             tool; R2_Testing.md. Hardware: the new club.
After R2:                    put R2's numbers in (R2_Testing.md section 6)
Before R3:                   G3 (using R2's calibration), G4; nice to have: the simulator's
                             shots made R2-like (distance curve, bias, deceleration)
Before R4:                   G5 (done), N6, tuning from R3 logs
```

Dependencies, for picking work:

- **M4** needs M1 + M2 + P2. Its R2 re-run needs the P2 robot-body mask and
  the club fix.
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

### R1 results (2026-12-03)

All the R1 scripts ran; none errored. The code and config changed on the robot
are on branch `r1-results` (with the logs in `r1_output_20261203.tgz`), not yet
merged. Each package's "R1 result" in section 6 has the details.

| # | What | Result | Where it went |
|---|---|---|---|
| 1 | Club clears ball, base, basket, floor | Yes | |
| 2 | Lowest lift that clears the basket, tucked | Gripper tip 80 cm up = lift 0.86 | `arm.MIN_LIFT` |
| – | Swing height | Gripper tip 43 cm up = lift 0.49; club head ~2 cm above the carpet | `robot_specs`, `swing.LIFT_HEIGHT` |
| 3 | Lowest wrist pitch at swing height | Not checked | `MIN_WRIST_PITCH` stays −1.57 |
| 4 | Smallest safe tucked extension | ~0.17 m | `TUCK_EXTENSION` stays 0.2 |
| 5 | Downswing speed at 0.5, 1, 2, 3, default | Not recorded. From the calibration: within 1–3 % at 1.0–2.5 rad/s | R2 |
| 6 | Top speed | Not recorded | R2; `MAX_DOWNSWING_SPEED` stays 3.0 |
| 7 | Club slips in the gripper | Never | |
| 8 | Look-at error | Not measured; on target by eye. The impact spot can't be seen | R2 (optional) |
| 9 | Picture upright | Yes | |
| 10 | Fastest roll the head followed | All speeds the robot hits | |
| 11 | Detection error and spread | Not measured; "fairly accurate" | R2 |
| 12 | Furthest detection | Not measured; always seen in open floor; lost behind obstacles and against bright white things | R2 |
| 13 | Ball touching the pin found | **Never** | P5 redesigned |
| 14 | Pin width at ball height | 8.6 cm | `course.yaml` |
| 15 | Pin width at 17 cm | 11.1 cm | `LIDAR_HEIGHT_FRACTION` 0.917 |
| 16 | Club head at impact | 5 points, slope ≈ −1; 0.747 m right at extension 0.2 | `config/club.yaml` |
| 17 | Face angle | ~0 (script: 0.065 rad) | `config/club.yaml` |
| 18 | Pin range | Always found within 3.5 m | |
| 19 | Pin readings' spread | Not measured | R2 |
| 20 | White box taken for the pin | Not tested | R2 |
| 21 | Smallest pin push noticed | Not tested; the pin never moves when hit | P5 drops it |
| 22 | Fastest tracked roll | Faster than the robot's shots | |
| 23 | Track stop-point error | Not measured | R2 |
| 24 | Behind a box | `LOST`, sensible predicted rest; error not measured | |
| 25 | Distance of the first sighting after a swing | 0.6–1.4 m (from the calibration tracks) | |
| 26 | Calibration | K 0.52, bias +28.5° ± 3.8°, scatter 52 %, decel 0.10 m/s², longest 2.8 m (10 shots) | `config/swing_calibration.yaml` |
| 27 | Obstacle map | Yes, roughly | |
| 28 | Failures | No command errored. Found: robot white square taken for the ball; the impact spot is hidden from the camera; the 2.5 rad/s shots were affected by a club problem | Follow-ups in P2, P4, M4, N4 |

Changes made on the robot: measured heights in `robot_specs.py`, the 20 cm
placement in `measure_club.py` and `calibrate_swing.py` (`--ahead`), and
`scripts/give_club.py`.

### R2: the new club, driving and lining up (no full strokes), plus R1's leftovers

**`R2_Testing.md` is the guide**: how to test everything in the simulator
first, the setup, each test step by step, the checklist with times, and the
numbers to record. In short, in order:

| # | What | Package |
|---|---|---|
| 1 | **The new club:** `give_club.py`; `run_tuck.py`; `run_swing.py` and `--stop-before-downswing` (the club's height above the carpet, the tuck and lowering clear everything); its length and the putter head's length | M2, G2 |
| 2 | `run_swing.py --speed S` for 0.5, 1, 2, 3 and default, and the top speed; slipping | M1 |
| 3 | `measure_club.py` (new `config/club.yaml`) | M3 |
| 4 | `run_detection.py`: with the club lowered, `debug_body.png` (the robot-body mask); error and spread at 0.5–3 m against a tape; furthest range; the ball touching the pin | P2 |
| 5 | `calibrate_swing.py --speeds 0.6 0.8 1 1.5 2 2.5 --repeats 3`; tape a few rest points; then `analyze_tracks.py` on its logs | M4, P4 |
| 6 | `go_to_goal.py` round a box with the launch's `use_map:=false` | N1 |
| 7 | `run_approach.py`: the stance check refusing a box; from three angles, `--show` (tape) and `--check` (a box in the swing arc); with Nav2 if 6 passed | G2, N2, N4, N5 |
| 8 | `run_search.py --hint` (near, away, behind a box) | P6, N3 |
| 9 | `run_hit_check.py` (into, just past, well past) | P5 |
| 10 | If time: pin spread and a white box near it; `MIN_WRIST_PITCH`; `run_track.py` behind a box; one `run_approach.py --swing` | P3, M2, P4 |

### R2 results (2026-12-05)

The new, stiffer club. Steps 3.1–3.6 of `R2_Testing.md` passed; 3.7 failed
(fixed offline, see N4); 3.8–3.10 weren't reached. The data are on branch
`r2-results` (`r2_output_20261205.tgz`), merged into `golf-planning` with the
numbers applied (branch `gp-r2-results-in`).

| # | What | Result | Where it went |
|---|---|---|---|
| 1, 2 | New club: tuck, `give_club.py`, lowering clear everything | Yes | |
| 3 | Swing height | Gripper tip 0.385 m (lift 0.445), ~1.5 cm under the club head | `robot_specs.SWING_TIP_HEIGHT` |
| 4 | Club drop | 0.37 m straight down (tip height − gap; ~44 cm along the angled club) | `robot_specs.CLUB_DROP` |
| 5 | Putter head length along the face | 27 cm | `feasibility.PUTTER_HEAD_LENGTH` (toe 0.135 m); `robot_body` club head; `preswing` arc |
| 6 | Lowest wrist pitch | Not checked | R3 (`MIN_WRIST_PITCH` stays −1.57) |
| 7 | Downswing speeds | Impact within ~2 % from 0.6 to 2.5 rad/s; 0.5 and default not measured | |
| 8 | Top speed | ~2.5 rad/s (3.0 asked → 2.5) | the calibration's range ends at 2.5 |
| 9 | Club slips | Never | |
| 10 | `club.yaml` | Slope ≈ −1; head at 0.2 m (−0.018, −0.713); face angle 8.4° | `config/club.yaml` |
| 11 | `debug_body.png` | Not tested (the camera didn't face the club) | R3 |
| 12–14 | Detection error, range; ball touching the pin | Not checked | R3 |
| 15 | Calibration (18 shots, 3.0 rad/s shots left out) | Table: 0.6 → 0.48 m, 0.8 → 0.53, 1.0 → 0.89, 1.5 → 1.44, 2.0 → 1.77, 2.5 → 1.77; bias +12.2° ± 3.2°; scatter 3 %; deceleration 0.17 m/s² | `config/swing_calibration.yaml` |
| 16 | Stop-point error | Not measured | R3 |
| 17 | Lost or wrong tracks | None | |
| 18 | `analyze_tracks.py` | rms 1.3 / 1.5 cm; suggests `HEAD_MOTION_SIGMA` 0.031 (applied) and `POS_SIGMA` 0.005 (kept at 0.02: a tighter gate misses bounces off the pin) | `tracker.py` |
| 19 | N1 | Planned round the box both ways | |
| 20 | Stance refusal | Right both times | |
| 21–25 | The approach | Failed: chased white things that weren't the ball (Nav2: back and forth endlessly; odometry: drove to a false ball), drove over the ball with a 30 cm-off `--ball`, once "saw" a ball behind the base | Fixed offline (N4) |
| 26–31 | Search, hit check, the rest | Not reached | R3 |

### R3 results (2026-12-07, one hour)

| What | Result | What changed (branch `gp-r3-fixes`) |
|---|---|---|
| Robot-body mask with the club lowered | Covers the arm, wrist and the white marker; not the floor | Arm radius 0.06 → 0.045 m, margin 3 → 2 px (the band was wider than the arm) |
| Approach (5 runs) | **Every run crashed** in the R3 log copy (`Logger severity cannot be changed between calls`); before that, one run **lined up** (0.1 cm, 0.2°, blind move 20.0 cm, pre-swing check ok, the gripper placed where the club would hit); two lost the ball at the last looks with the arm extended between the camera and the ball | The log copy calls the logger from one line per level; the simulator's logger enforces rclpy's rule; the approach keeps the arm tucked (it chooses the extension, the swing sets it) |
| Ball position from far and close | ~12 cm apart (far (1.54, −0.58), close (1.55–1.59, −0.65 to −0.74)); the pin by lidar ~20 cm left of (2.5, 0): perhaps the start heading a few degrees off the tape | `run_approach.py` re-measures the ball after staging and aims from there (G4 too, on its branch) |
| White things far away | Ignored by every look | |
| `pytest -k "not sim"` on the robot | 13 failures: `cv_bridge.cv2_to_imgmsg('bgr8')` raises `KeyError: 16` there (its OpenCV build); only tests and the simulator's camera use it | `ros_utils.image_msg` builds images without it; the robot's own code reads images with `imgmsg_to_cv2`, which works |
| Hit check, one shot, search | Not reached (time) | R4 |

The R3 data: branch `r3-results` (`r3_output_20261207.tgz`), merged.

### R3: R2's leftovers, then single strokes

**R3 is one hour** (R4 then four): `R3_Testing.md` is its guide, the most
important of R2's leftovers in priority order (the fixed approach, the
robot-body mask, the hit check, one real shot, the search). G3 and G4 come
after R3, before R4. R2's leftovers in full:

1. 3.4 A (`debug_body.png` with the club lowered and in view), 3.4 B–C
   (detection error, range, the ball touching the pin);
2. 3.7 again with the fixes: the floor clear of other white things first, then
   with a white scrap near the ball (it must stop and list it); `--show` and
   `--check` from three angles; with Nav2;
3. 3.8 (search), 3.9 (hit check), 3.10 if time;
4. the lowest wrist pitch; the tracker's stop-point error against a tape.

Then single strokes with `run_stroke.py` (G4):

1. straight 1–2 m;
2. straight 3 m;
3. with a box between ball and pin;
4. a bank shot;
5. a ball near a wall (should choose to play it away from the wall, or ask for
   help).

Tune G1 (`e`, deceleration) and `OVERSHOOT` from the logs.

### R4 results (2026-12-07, ~3.5 hours)

Single strokes only: no games, nothing on the course (time). About half the
runs in the tarball are simulator runs on the robot's computer (no
`HelloNode` lines in their `log.txt`); only the robot runs are counted here.

| What | Result | What changed (during R4, commit `r4`) |
|---|---|---|
| Approach (18 runs) | Lines up within 0.3 cm and 0.3° when it gets there. First stopped where the last translate brought the ball under the tucked arm (masked); the re-measure from staging was 8–13 cm (once 41 cm) from the first look | The hidden ball is followed on odometry (`approach.predict_ball`, `ball_detector.hidden_by_body`, up to `MAX_HIDDEN_TRAVEL` 0.4 m); one ball-like thing in view is trusted when the ball isn't where expected (`ball_detector.sole_ball`, in the approach and the re-measure) |
| Pre-swing check with the club lowered | Called off lined-up swings: lidar returns on the club's shaft (16–20 cm from the wrist, 3.5–4.7 cm beside its line) | `CLUB_SELF_WIDTH` 4 cm; the swept area starts at the club's measured angle; the planner's stance uses the same area (`feasibility.SWEEP_*`) |
| A box between ball and pin | The first look couldn't see its near side; the pre-swing check (rightly) called off three strokes; two re-plans ended stuck | The stroke re-plans with the lidar's view from the stance (`stroke.refresh_grid`, `MAX_REPLANS` 2); sim scenario `stroke_close_box` |
| Hit check (2 runs) | 6/6 right; then 3 right and 1 false hit (a jumpy 4-point track: its first point, 6 cm from the pin, isn't smoothed) | — |
| Search (10 runs) | Found at the hint, and by driving to a viewing spot behind the box; the sweeps "found" tape and other small white things far from the hint | — |
| Strokes (14) | 2 HIT (touched the pin or came very close), 4 MISS, 2 failed, 2 stuck, 3 stopped by hand. After the swing the tracker lost the ball and locked onto tape or small white objects: every far-off rest (and the 30 s timeouts) came from that | — |
| The club at impact | One mis-hit: the club was positioned wrongly and sent the ball ~48° left of the aim | — |
| Ctrl-C during a drive | A second exception: `base.stop_base` publishes after rclpy has shut down | — |

The R4 data: branch `r4-results` (`r4_output_20261207.tgz`), merged. The sheet
wasn't filled in.

**The far look's offset (analysed 2026-12-08).** Every robot run's first look
and re-measure, against the approach's close looks (~0.9 m, head on the ball,
taken as the truth):

| Runs | Depth | First look | Re-measure (head on the ball) |
|---|---|---|---|
| 6 (14:51, 14:53, 15:44, 16:35, 16:41, 16:59) | unaligned (`depth/image_rect_raw`) | 10-23 cm, sometimes another place | 10-25 cm |
| 13, ball 22-37 deg off the picture's centre | aligned | ~7 cm too close, 4-10 cm to the left (1.7-1.8 m); ~5 / ~3 cm at 1.2 m | within 1.2 cm |
| 2, ball 11-14 deg off centre | aligned | 3.6-5.5 cm | within 1.2 cm |

- **Unaligned depth** was a startup race. `ball_detector.setup` listed the
  topics a few ms after the node started, before ROS discovery had found the
  camera, so it fell back to the unaligned depth for the whole run (logged
  `... is not published` at 0.01 s, though detection then worked). It caused
  the 41 cm "remeasure" jump, both "ball lost after staging" runs, and the
  stroke stopped by the 0.8 m travel limit. Fixed: `setup` waits up to 10 s
  for the colour and aligned-depth topics, and says loudly if it must use
  unaligned depth.
- **Off-centre error**: it grows with how far the ball is from the picture's
  centre and with range. It isn't a tilt or height error, which would show
  in the centred measurements too. It's probably the lens's distortion or the
  depth-to-colour alignment near the edges. Fixed in use, not at the source:
  the stroke points the head at the ball and measures again before planning
  (`stroke.centred`).


### R5 and R6 (one hour each)

R5: full games in the test room (`play.py`), after the R4 fixes:
`R5_Testing.md` (four games: the open floor with a check of the new log lines,
tape on the floor, a far pin, a box between ball and pin). R6: the WVH course
(localize, set the pin, games). The old R4 plan, for reference:

**R4 was four hours**: `R4_Testing.md` is its guide. First R3's leftovers (the
hit check, the search), then single strokes with `run_stroke.py` (a dry run,
the open, a lay-up, round a box with Nav2, by a wall), then games with
`play.py`:

1. test room: 2–3 games with different layouts;
2. WVH course: localize, set the pin, and play 2–3 games.

Note strokes per game and every help request, with its cause.

---

## 9. Risks and open questions

- **Wrist speed and power.** R1: 2.0 rad/s rolls about 2.8 m on carpet, so
  power is enough for the test room; the top speed isn't known yet (R2). The
  shortest calibrated shot (1.0 rad/s) is already 1.1 m, so short putts need
  slower speeds calibrated (R2).
- **Aiming accuracy.** The hit window is about ±1.2° at 3 m; R1's swing scatter
  is ±3.8°, and the ball leaves ~28° left of the heading. The planner (G3)
  should prefer getting close first, and the 28° must be allowed for in every
  stance (G2, N4). If the club changes, the bias changes: re-calibrate.
- **The long putter head.** 27 cm along its face: the stance check needs
  13.5 cm free either side of the ball's line out from the wrist, so balls
  near walls have fewer playable directions than with the 5 cm guess.
- **Short maximum shot.** The new club's roll flattens at ~1.8 m above 2
  rad/s: longer distances need several strokes; G3 must plan for that.
- **White things on the floor** look like the ball (R2 3.7). The approach now
  stops when it sees more than one; the game (G4) needs the tracker's hint to
  pick the right one.
- **The new club.** It is stiffer than R1's. Everything measured with the old
  one may change: the club's height above the floor at the swing (the swing
  lift), `config/club.yaml`, the speed-to-distance curve and the ~28° leftward
  bias (which came from the club staying in contact through an arc). R2
  re-measures all of these before anything that depends on them.
- **Guessed geometry, to measure in R2:** the putter head's length
  (`feasibility.CLUB_TOE`, 5 cm), and the shortest arm extension whose swing
  clears the base (`approach.SWING_EXTENSION_RANGE`, from 0.10 m).
- **Distance model.** K·speed² fitted R1's shots badly (52 % scatter); the
  power law k·speed^p brings it to 14 %. That is still about ±40 cm at 2.8 m,
  so long shots stay rough.
- **The impact spot is hidden from the camera.** The last ~20 cm of the
  approach is blind (odometry only), and the pre-swing check can't see the ball
  at the club (N4, N5).
- **False balls on the robot's body.** A white square on the robot (an ArUco
  marker on the wrist) was taken for the ball in R1. The robot-body mask
  (P2) handles it offline; R2 checks it on the robot (`debug_body.png`).
- **Tracking a fast ball** at about 15 fps with a camera whose head moves
  slowly, and can't move at all until the downswing has finished (one driver
  goal at a time, see P4). Mitigations: aim the head ahead of the shot before
  swinging, use a wider view (higher tilt), and lean more on prediction and the
  search afterwards.
- **Ball next to the pin** merges in the white mask. R1: the detector never identified
  a ball touching the pin, and the pin never moves, so hit detection relies on
  the track and a search afterwards (P5).
- **The final approach that drove away** (`final_approach.py`). N4 uses
  position-mode relative moves instead, which avoids the `cmd_vel` controller.
  Still, check signs (backwards lidar, sideways camera) with unit tests and a
  slow first robot run.
- **Floor surface:** the test room is carpet; the WVH course may differ:
  re-run M4 there.
- **Detected obstacles that move or disappear** (people walking by). F2 decays
  marks over time and clears cells the lidar sees through.
- **Open question:** what if the ball comes to rest touching the pin without a
  clear track (for example placed there by a person)? The detector
  hasn't identified a ball there so far, so treat it as a hit only if the track
  shows contact; otherwise ask (F4).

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
  - M4 models distance as K·speed², with the deceleration from the tracks
    (changed to k·speed^p after R1);
  - order of work: all of P4 and M4 are before R1, since the R1 checklist uses
    them.
- 2026-12-03: R1 robot session (branch `r1-results`, not merged yet): measured
  heights (`robot_specs`), 20 cm ball placement in `measure_club.py` and
  `calibrate_swing.py`, `give_club.py`, `config/club.yaml`,
  `config/swing_calibration.yaml`.
- 2026-12-04: R1 results written into this plan (section 8, and an "R1 result"
  in each tested package); status updated. On `r1-results`: the calibration is
  refit from the last run's 10 good shots (shots 8 and 12 left out); pin width at
  ball height 0.086 and `LIDAR_HEIGHT_FRACTION` 0.917 from R1's measurements
  (the simulator's pin profile too); the swing height comment fixed; the
  simulator's club and simulated person updated for the measured club and the
  20 cm placement. Plan
  changes: P5 judges hits from the track and a search (the pin doesn't move;
  the detector never identified a ball touching it); N4 lines up with the ball 20 cm ahead of the
  club head and moves the last 20 cm blind; stances allow for the swing's 28°
  leftward bias; follow-ups before R2: robot-body mask (P2) and a better
  distance model (M4); R2 adds R1's unmeasured numbers and slower calibration
  speeds.
- 2026-12-05: M4 follow-up (branch `gp-m4-distance-model`): distance =
  k·speed^p, fitted on the logs (R1: 1.13·speed^0.99, scatter 14 % instead of
  52 %); `calibrate_swing.py --skip`; the calibration refit.
- 2026-12-05: P2 follow-up (branch `gp-p2-robot-body-mask`): the robot-body
  mask (`perception/robot_body.py`, `detect_ball(body=True)`,
  `debug_body.png`); the simulator draws the arm, gripper, club and the wrist
  label and reproduces R1's false ball without the mask.
- 2026-12-05: P4 follow-up (branch `gp-p4-track-noise`): R1's jumpy points
  are mostly across the line of sight, while moving; points are now timed by
  their image's stamp, each detection's noise grows with the head's speed and
  range (also for a new filter's first point), and the head is logged with each
  point (`Track.head`). All three R1 fixes are merged into `golf-planning`.
- 2026-12-05: P5 (branch `gp-p5-hit-judgement`): `game/hit.py` judges hits from
  the smoothed track (close pass, a bounce near the pin, or lost at the pin
  and not found), asks the person when unsure; `run_hit_check.py` and a
  `hit_check` sim scenario (4 of 4 right).
- 2026-12-05: N3 (branch `gp-n3-viewpoint`): `navigation/viewpoint.py` picks a
  reachable spot 1–2.5 m from where the ball should be, with a clear line of
  sight on the obstacle map, preferring short drives, the last-seen side and
  ~1.5 m range.
- 2026-12-05: F3 fake Nav2 (branch `gp-f3-fake-nav2`): `devtools/sim/fake_nav.py`
  (A* round walls, boxes, pin and the marked ball; stops within Nav2's
  tolerance, not on the goal; only in navigation mode); the sim records the
  base touching the ball.
- 2026-12-05: N1 (branch `gp-n1-test-room-nav2`): `use_map:=false` for the
  navigation launch (map = odom, rolling global costmap, no AMCL or keepout);
  `test_room_driver` in `course.yaml` (default `odom_drive`).
- 2026-12-05: N2, N4, N5 (branch `gp-n2-n4-n5-approach`): the shot pose turns
  for the swing's 28° bias; the staging drive (Nav2 with the ball marked, or
  odometry); the precise approach (`navigation/approach.py`: heading,
  extension or sidestep, along, then the blind 20 cm); the pre-swing check
  (`game/preswing.py`: last look, blind-move odometry, lidar in the swing
  arc); `swing(extension=)`; `run_approach.py`; sim scenarios `approach` and
  `arc_box`.
- 2026-12-05: P6 (branch `gp-p6-search-hint`): `find_ball_from_hint` (look at
  the hint and round it; drive to N3's viewing spot if none of it is in view;
  sweep; ask for help); `scan_for_ball` turns up to a full circle; P5's look
  after a lost track uses it; `run_search.py`; sim scenarios `search_hidden`,
  `search_open`.
- 2026-12-05: G2 (branch `gp-g2-feasibility`): `game/feasibility.py` (stance
  with base room at three poses and the club's sweep including its toe;
  playable directions; distance to the pin by ball path); `run_approach.py`
  checks the stance before driving.
- 2026-12-05: Track analysis tool (branch `gp-track-analysis`):
  `scripts/analyze_tracks.py` reports how jumpy the logged tracks are and
  fits `HEAD_MOTION_SIGMA` from the head data P4 logs.
- 2026-12-05: Plan brought up to date before R2: the status of every
  package, the codebase summary, the order of work, R2's outline (section
  8), and the risks (the new, stiffer club; geometry still guessed).
  `R2_Testing.md` written: the R2 guide, including re-measuring everything
  that depends on the club.
- 2026-12-07: R2 (2026-12-05) ran to 3.6; 3.7 failed (the approach chased white
  things that weren't the ball, and a wrong `--ball` made it drive over the
  ball). Fixed on branch `gp-approach-fixes`: the pin ignored, the ball checked
  with the camera before driving, several ball-like things stop it, looks only
  near where the ball should be, safety along each move and a travel cap,
  every move logged; a base footprint box for detections under the robot; sim
  decoys and R2's layout as scenarios. R2's other results are on branch
  `r2-results` (not merged yet).
- 2026-12-07: R2's results brought in (branch `gp-r2-results-in`, merging
  `r2-results`): the new club's `club.yaml` and swing height, `CLUB_DROP`
  0.37, the 27 cm putter head (stance check, robot-body mask, pre-swing
  check), the calibration refit without the 3.0 rad/s shots with a distance
  table (the roll flattens above 2 rad/s; bias 12.2°),
  `HEAD_MOTION_SIGMA` 0.031; the R2 results table; R3 starts with R2's
  leftovers. The hit-check sim test runs at 3x (at 5x it was load-dependent).
- 2026-12-07: R3 will be one hour, R4 four: `R3_Testing.md` (the fixed
  approach, the robot-body mask, the hit check, one real shot, the search, in
  that order); G3 and G4 move to before R4.
- 2026-12-07: Run logging for R3 (branch `gp-run-logging`): `GameRecord`
  gains `capture_logs` (log.txt), `start_trace` (trace.csv: pose, odometry,
  mode, joints at 5 Hz), `guard` / `guard_last` (an error or Ctrl-C recorded
  with its traceback) and `save_json`; `run_approach.py` also saves pictures
  of what the camera saw at the start and at every look (candidates, the
  chosen ball, the expected position, the pin, the masked body), each look's
  numbers, the stance map and the pre-swing lidar scan; `run_hit_check.py` and
  `run_search.py` save the log and trace. So R3 needs only the output tarball.
- 2026-12-07: G3 (branch `gp-g3-shot-planner`, not merged into
  `golf-planning` on request): `game/shot_planner.py` (directions with an ok
  stance, speeds across the calibration, noisy rolls with bounces, scored by
  P(hit) and where misses end by ball path; coarse to fine, under 1 s) and
  `scripts/plan_shot.py`.
- 2026-12-07: G4 (branch `gp-g4-stroke`, from `gp-g3-shot-planner`, not merged
  on request): `game/stroke.py` (pin, ball, plan, staging with fallbacks,
  approach, checked swing with tracking, judgement; all logged) and
  `scripts/run_stroke.py`; the simulator's shots follow the calibration
  (`use_calibrated_swing`, `stroke_*` scenarios).
- 2026-12-07: R3 results in (branch `gp-r3-fixes`, merging `r3-results`):
  the log copy fixed (one logger line per level; the simulator's logger now
  enforces rclpy's rule; a test with the real ROS logger); the approach keeps
  the arm tucked while looking; the arm mask narrowed; `run_approach.py`
  re-measures the ball after staging; images built without cv_bridge in the
  tests and the simulator (`ros_utils.image_msg`), so they run on the robot.
- 2026-12-07: R3's fixes merged into `gp-g4-stroke` (from `golf-planning`);
  G4 re-measures the ball after staging and re-aims the shot (`reaim`); the
  stroke and hit-check sim tests check that a judgement is never wrong (a
  touch whose bounce the camera misses is rightly unsure).
- 2026-12-07: `golf-planning` merged into `main`; G3 and G4 merged into
  `golf-planning`.
- 2026-12-07: G5 (branch `gp-g5-game`): `game/play.py` is the game loop
  (`play_game`, `next_step`: strokes until a hit, help when stuck, lost or
  failing, localization before every stroke on the course); `scripts/play.py`
  runs it with logging (`output/games/<time>_game/`). The re-measure after
  staging now switches to position mode (the head didn't move in navigation
  mode). Unit tests for the decisions, sim games.
- 2026-12-07: `R4_Testing.md` (branch `gp-r4-guide`). Everything R4 runs saves
  what's needed to piece it together afterwards:
  - every help request and its answer goes in the run's `game.json`
    (`help.ask_for_help` records it);
  - the settings include the git commit and the config files' text;
  - each stroke keeps its own obstacle map (`NN_obstacles.npz`) and its
    pre-swing lidar scan;
  - the game records each localization check;
  - `check_localization.py` and `set_target.py` log to `output/games/`;
  - the guide tees T1 and T2 into `output/sessions/`.
- 2026-12-08: R4 results in (branch `gp-r4-results`, merging `r4-results` with
  the fixes made during R4: the hidden ball followed on odometry, one
  ball-like thing trusted, the pre-swing check ignoring the club's shaft, the
  stroke re-planning when the swing arc is blocked). Two more one-hour
  sessions: R5 (test-room games), R6 (the course).
- 2026-12-08: R4 fixes before R5 (branch `gp-r5-fixes`):
  - **Decoys** (`perception/decoys.py`): ball-like things seen while the ball
    is known are remembered for the game and excluded from every later
    detection: the stroke's first look, a look along the shot just before the
    downswing, and each hit-check roll. Nothing is learned within 25 cm of the
    pin. Things seen there before the shot are kept as **pin slivers**: the
    tracker ignores them and the hit judgement doesn't count them.
  - With several ball-like things in view and a person there, the stroke asks
    which is the ball (and learns the others).
  - **Tracking from impact**: `arm.move_and_measure(on_pass=)` fires when the
    wrist passes the ball. The tracker starts then, in a thread, and the head
    follows once the downswing is over. R4's tracking began ~2 s after impact,
    when the ball had rolled 0.7-1.9 m.
  - **Tracker limits**: no detection beyond the shot's reach (its calibrated
    roll + 0.5 m), and a predicted rest is kept within it. Stop detection works
    at the robot's 2.5-3.5 frames/s (3 points over 1 s within 1.5 s: R4 waited
    the 30 s timeout every time).
  - **Next hint**: the planned rest if the track's is out of reach.
  - **Hit judgement**: the running median smooths the track's ends; a stretch
    faster than 3 m/s is a jump, not a path; a path hit needs 3 points (R4's
    false hit is a test).
  - **`run_hit_check.py`**: takes the ball nearest where it was put (within
    0.5 m) and learns the rest as decoys.
  - **`base.stop_base`**: returns quietly after a Ctrl-C.
  - **Terminal**: `ros_utils.floor_pose` replaces HelloNode's
    `get_robot_floor_pose_xya`, which printed a 4x4 matrix on every call (the
    trace, the driving, the approach). Every script's logger is a
    `ros_utils.QuietLogger`: routine lines (`move_to_pose:`, `Moving:`,
    `find_ball:`, `scan: looking at`, runner-up shots) go to the run's
    `log.txt` and `output/logs/<time>_<script>.log` but not the terminal.
  - Sim scenarios `stroke_tape`, `hit_check_tape`.
- 2026-12-08: the far look's offset analysed (section 8, R4 results; branch
  `gp-r5-offset`): a startup race made a third of R4's runs use the unaligned
  depth (`ball_detector.setup` now waits for discovery); with aligned depth
  the error grows off the picture's centre, so the stroke measures the ball
  with the head on it before planning.
- 2026-12-08: fake AMCL and map for the simulator (branch `gp-f3-fake-amcl`):
  `devtools/sim/fake_amcl.py`, `sim_run.py --course` / `--amcl-error`, and
  scenarios `course_open`, `course_wrong_start`, `course_lost`; latched topics
  in the fake node; the map frame and the fake Nav2's goals carry AMCL's
  error. N6 tested with it. `check_localization.py` runs on a HelloNode.
- 2026-12-08: `R5_Testing.md` (one hour, test-room games).
- 2026-12-09: `r6-results` merged into `main` (R5 and R6: the Monadnock
  offsets, forced shots, the right-to-left sweep, the one-turn tuck, the pin
  left out of the swing arc; R6's first game to a hit, in 3 strokes on the
  open floor). The session guides and tarballs removed from `main` (they are
  on `r6-results`).
