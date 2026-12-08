# Running scripts without the robot (the simulator)

`scripts/sim_run.py` runs a robot script, unchanged, against a simulated Stretch
in a simulated room. Use it to check that a script works before robot time:
every script in the R1 checklist (`PLAN.md`) runs in it.

```bash
source ~/ament_ws/install/setup.bash        # no launch files needed
cd ~/mini_golf
python3 scripts/sim_run.py [--scenario open] [--speed 4] [--ball X Y] [--pin X Y] SCRIPT [ARGS...]
```

Examples:

```bash
python3 scripts/sim_run.py run_detection.py --frame base_link --n 5
python3 scripts/sim_run.py --scenario club run_swing.py --speed 2.0
python3 scripts/sim_run.py --scenario club run_track.py --swing --speed 2.0
python3 scripts/sim_run.py --scenario empty measure_club.py --no-save
python3 scripts/sim_run.py --scenario empty --speed 5 calibrate_swing.py --speeds 1 2 --repeats 2 --no-save
python3 scripts/sim_run.py --scenario boxes run_target_detection.py --at 3.5 0.0 --move-test
python3 scripts/sim_run.py --ball 2.0 -0.5 run_track.py
```

The script's log is printed as usual. At the end the sim prints where the ball,
the pin and the robot ended up, and what happened (`hit`, `bounce`, `pin_hit`).
`--speed` runs the whole thing (script and simulation) that many times faster
than real time. Up to ~5 is fine; much faster and the camera can't render
frames quickly enough.

**Nothing reaches a real robot.** The sim starts ROS on its own domain
(`ROS_DOMAIN_ID=87`, localhost only), and the fake node publishes nothing to
ROS. It's still best not to run it on the robot's computer while the robot is in
use.

## What is simulated

| Part | How |
|---|---|
| Arm, wrist, gripper, head joints | Move at set speeds (or the velocity the goal asks for), within the joint limits, only in position mode. Reported on `/joint_states` with velocities |
| The driver's goal handling | One goal at a time: a new goal cuts a running blocking `move_to_pose` short, and a goal within 0.2 s of a running one is rejected, as on the robot |
| Base | `translate_mobile_base` / `rotate_mobile_base` in position mode; `/stretch/cmd_vel` in navigation mode. If the base ever overlaps the ball, the ball is pushed out and the event `base touched ball` is recorded (the rules don't allow it) |
| Nav2 (`navigate_to_pose`) | `devtools/sim/fake_nav.py`, swapped in for rclpy's ActionClient, so `goal.go_to` and `go_to_goal.py` run unchanged. A* on a 5 cm grid round the walls, boxes and pin, and round the ball only if the game marked it on `/ball_obstacle` (the lidar can't see it). Drives at 0.3 m/s, only in navigation mode, and stops up to 8 cm / 7° off the goal (inside Nav2's 0.15 m / 0.25 rad tolerance), so later steps have real errors to fix. Aborts if the goal is blocked or unreachable |
| Head camera | 424 × 240 colour and aligned depth (mm, with noise), 15 fps, mounted on its side as on the robot. Camera pose from the robot's URDF |
| Lidar | `/scan_filtered` and `/scan`, 720 beams, 17 cm up, facing backwards. Sees the walls, boxes taller than 17 cm, and the pin |
| TF | `map` = `odom` (unless the fake AMCL is off: then `map` is off by its error), `base_link`, head links, camera optical frames, `laser` |
| AMCL and the map (course mode: `--course` or a `course_*` scenario) | `devtools/sim/fake_amcl.py`: a latched `/map` of the room's walls only (furniture isn't on the real map either), and a latched `/amcl_pose` at 2 Hz: the true pose moved by the world's `amcl_error`, with `amcl_std` as its uncertainty. `amcl_events` make it lose the robot after driving so far. The map frame in TF and the fake Nav2's goals use the same error, so a wrong estimate drives the robot to the wrong place. When a prompt asks for the 2D Pose Estimate, the simulated person sets it (the error goes) |
| Ball | Rolls with a constant deceleration (0.4 m/s²), bounces off walls, boxes and the pin, keeping 60 % of its speed |
| Club | Its head (the measured club in `config/club.yaml`, `club.club_head_at_impact`, or the hand measurements without it; turned about the wrist by the wrist yaw) hits the ball if it sweeps through it while the club is low |
| Robot body in the picture | The arm, wrist, gripper and club, drawn dark (they hide what's behind them), and a white label on the wrist (an ArUco marker on the robot) whose depth pixels show what's behind the arm. That is R1's false ball: without the detector's robot-body mask the label is taken for a ball on the floor. The arm links and markers are also in the fake TF (`robot_model.arm_frames`; the gripper pointing down, as R1's heights say) |
| Pin | A bowling pin's profile. A hard hit nudges it 2 cm |
| The logger | Like the robot's (rclpy): a line of code that logs may only ever log at one level; a second level from the same line raises `ValueError('Logger severity cannot be changed between calls.')`, as it did on the robot in R3 |
| The person | Answers prompts: places the ball at the club head ("place the ball..."), takes it away, slides it along the club face, pushes the pin (1, 2, 3 cm then `q`), rolls the ball when the log says "roll the ball now", sets the 2D Pose Estimate when asked, answers whether the ball really touched the pin truthfully, `y` to other y/n questions, otherwise presses Enter |

Scenarios (`src/mini_golf/devtools/sim/scenarios.py`; the robot starts at the
odom origin, facing +x, stowed):

| Scenario | Room |
|---|---|
| `open` | Ball at (1.2, −0.4), pin at (3.5, 0) |
| `club` | Ball where the club head hits, pin at (3.5, −0.9) |
| `empty` | No ball (scripts that ask for it to be placed) |
| `boxes` | `open` plus two round boxes taller than the lidar |
| `pin_touch` | Ball touching the pin at (1.5, 0) |
| `search_hidden` | Ball at (2.7, 0.05) behind a 60 cm box at (2, 0): `run_search.py --hint 2.7 0.0` must drive to see it |
| `search_open` | Ball at (2.1, -0.35) in the open: `--hint 2.0 -0.3` finds it at the hint, `--hint 2.0 1.2` by the sweep |
| `approach`, `arc_box` | Ball at (1.5, -1.0), pin at (3.5, 0); `arc_box` adds a box in the club's follow-through: `run_approach.py --ball 1.5 -1.0 --target 3.5 0.0 [--swing 2.0]` |
| `stroke_open`, `stroke_far`, `stroke_box`, `stroke_stuck` | For `run_stroke.py` and `play.py` (test room), with **shots like the robot's**: the ball rolls the calibration's distance for the wrist speed, leaves its bias left of the heading, with its scatter, and slows at its deceleration (`World.use_calibrated_swing`). The ball 1.2 m from the pin in the open; the pin 3.3 m away (a lay-up); a box between ball and pin; the ball against a wall (stuck) |
| `stroke_close_box` | The ball at (1.6, −0.77), the pin at (2.5, 0.4) and a box the lidar only sees from within 0.8 m, where the shot's follow-through goes (R4): the pre-swing check finds it and the stroke re-plans |
| `stroke_tape`, `hit_check_tape` | `stroke_open` / `hit_check` with pieces of tape on the floor (R4's false balls): learned as decoys and never tracked |
| `course_open`, `course_wrong_start`, `course_lost` | The real-course mode (map frame, Nav2, the localization check): localized; the 2D Pose Estimate set 0.8 m and 20° off at the start; AMCL losing the robot after it has driven 0.5 m (N6: the check before the next stroke finds it) |
| `hit_check` | Pin at (2, 0), no ball; for `run_hit_check.py --pin 2.0 0.0`: the simulated person puts the ball 1 m short of the pin and rolls it straight at it, 6 cm past its edge, well past it, then too slowly (in turn), and answers truthfully whether it touched |

## Not simulated yet

AMCL's own behaviour (the fake reports a set error, it doesn't localize from the lidar), Nav2's
recovery behaviours and costmap details (the fake plans on the true obstacles,
not on what the lidar has seen), the base and mast in
the camera picture (only the arm, gripper, club and wrist label are drawn), the
basket, and anything about how the real hardware differs: the simulated shots
roll shorter than R1's and don't curve left. Those come with the rest of F3 (`PLAN.md`).

## Files

| File | What it is |
|---|---|
| `scripts/sim_run.py` | Command line |
| `src/mini_golf/devtools/sim/runner.py` | Runs a script against the fake; the simulated person (`Answerer`) |
| `src/mini_golf/devtools/sim/fake_node.py` | `FakeHelloNode`, `FakeTF`, the physics, camera and lidar loops |
| `src/mini_golf/devtools/sim/world.py` | The room, ball, pin, boxes and base |
| `src/mini_golf/devtools/sim/fake_amcl.py` | The fake AMCL and map server (course mode) |
| `src/mini_golf/devtools/sim/sensors.py` | Rendering the camera images and lidar scans |
| `src/mini_golf/devtools/sim/robot_model.py` | Head, camera and lidar transforms from the URDF; joint speeds |
| `src/mini_golf/devtools/sim/sim_time.py` | The faster-than-real-time clock |
| `src/mini_golf/devtools/sim/scenarios.py` | Ready-made rooms |
| `tests/test_sim.py` | Its own tests, and a few scripts run end to end |
