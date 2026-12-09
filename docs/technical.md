# Technical guide

How the code works, subsystem by subsystem: the maths, the algorithms and
where each is implemented. The [README](../README.md) explains what the robot
does and how to run a game. This page is for working on the code.

File references are to `src/mini_golf/` unless they say otherwise. Every
constant named here is defined at the top of the module it's mentioned with.

Contents:

1. Conventions: frames, angles, units
2. The robot and club model
3. Perception: ball, pin, robot body, decoys, the head
4. Tracking the ball and judging the hit
5. The world model: the obstacle grid
6. The shot model and the ball's roll
7. Shot planning: directions, speeds, stances
8. Orientation and paths: where to stand and how to get there
9. The precise approach
10. The swing and the pre-swing check
11. Finding the ball again: the search
12. Game control
13. Infrastructure: logging, ROS helpers, the simulator
14. Tuning constants

---

## 1. Conventions: frames, angles, units

**Units:** metres, radians and seconds throughout. A 2D pose is `(x, y, yaw)`.

**Frames:**

| Frame | What | Used for |
|---|---|---|
| `base_link` | The robot's base: x forward, y left, z up, origin on the floor between the wheels | Everything relative to the robot: the club head, the approach's corrections, the pre-swing check |
| `odom` | The driver's wheel odometry, starting where the driver started | The world frame in the test room |
| `map` | The saved WVH map; AMCL publishes `map → odom` | The world frame on the real course |
| `camera_color_optical_frame` | The head camera: z along the view, x right, y down **in the raw image** | Deprojecting pixels |
| `laser` | The lidar on the base, 17 cm up, facing backwards (yaw π) | Lidar returns |

`game/course.world_frame()` returns `map` or `odom` depending on
`course.USE_MAP`. Positions passed between modules are always in that frame,
or in `base_link`.

**Angles:**
- **Yaw:** counter-clockwise from +x, so positive turns left.
- **Wrist yaw** (`joint_wrist_yaw`): 0 is the gripper pointing straight out to
  the robot's right (`arm.WRIST_YAW_OUT`), which is the impact angle.
  Negative turns it back (the backswing, −1.57), positive forward through the
  follow-through (1.0) towards the front (1.57) and inside (3.05, the tuck).
- **Head:** `joint_head_pan` 0 looks forward, positive looks left (limits
  −3.9…1.5). `joint_head_tilt` 0 is level, negative looks down (−1.53…0.79).

**The camera is mounted on its side** (rotated 90° counter-clockwise):
- raw image +u (right) is "down" in the world;
- raw image −v (up) is "right".

`head.CAMERA_ROTATED_CCW` handles this in `pixel_correction`.
`ball_detector.upright_picture` turns pictures upright for the logs.

**2D transforms.** A point `p` in `base_link` for a robot at `(x, y, θ)` is, in
the world:

```
world = (x + cos θ · px − sin θ · py,  y + sin θ · px + cos θ · py)
```

and the inverse is `preswing.to_base` and `approach.predict_ball`. 3D
transforms come from TF as 4×4 matrices (`ball_detector.transform_matrix`
builds one from a quaternion and a translation).

**The robot's own pose** comes from HelloNode's `get_robot_floor_pose_xya()`:
TF `base_link → odom` (or `map`), reduced to `(x, y, yaw)`. In `map`,
`navigation/goal.map_pose` also rejects a pose older than `POSE_MAX_AGE`.

---

## 2. The robot and club model

`robot_specs.py` holds the measured geometry:
- the lidar mount;
- the robot's radius: `ROBOT_RADIUS` 0.27 m, the same as Nav2's
  `robot_radius`;
- how far the arm's end is out from the base (`ARM_END_OUT_AT_NO_EXTENSION`);
- the gripper tip's height relative to the lift (`GRIPPER_TIP_ABOVE_LIFT`);
- the tip's height at the swing (`SWING_TIP_HEIGHT`, 0.385 m) and when tucked;
- the club's drop from the tip to the bottom of its head (`CLUB_DROP`).

**The club head at impact** (`manipulation/club.py`, `ClubModel`). This is
where the ball's centre is when the club face touches it, with the wrist yaw at
0 and the club at swing height, in `base_link`, as a function of the arm
extension `e`:

```
head(e) = (ax + bx·e,  ay + by·e)
```

- **Fitted:** a least-squares straight line through the points measured by
  `scripts/measure_club.py` (`config/club.yaml`, `impact_points`). The arm
  telescopes straight out to the right, so `by ≈ −1` (the head moves 1 m right
  per metre of extension) and `bx ≈ 0`.
- **Without measurements:** the hand formula
  `(GRASP_X, −(ARM_END_OUT_AT_NO_EXTENSION + e + CLUB_REACH))`.
- **Inverting it** gives the extension that puts the head at a lateral offset
  `y`: `e = (y − ay)/by` (`extension_for`, clamped to 0…0.5).
- **`FACE_ANGLE`:** the direction the face pushes the ball, measured by sliding
  the ball along the face and taking the perpendicular that points forward.

`swing.CLUB_HEAD_AT_IMPACT` is `head(swing.ARM_EXTENSION)`, the default 0.2 m
extension. The approach picks the actual extension for each shot (section 9).

---

## 3. Perception

### 3.1 Ball detection

`perception/ball_detector.py`, `detect_balls(node, frame, roi, exclude,
body)`. It works on the latest colour image and the depth image aligned to it.
Setup waits for both topics to be discovered, so it never pairs the colour
image with the unaligned depth. For each frame:

1. **White mask.** Convert to HSV, then `inRange(H 0–179, S 0–30, V 200–255)`.
   A 2×2 morphological open removes specks, and a 3×3 close fills small holes.
   The kernels are small on purpose: a far ball is only a few pixels across.
2. **Crop** to a region of interest (tracking passes one, ±60 px round the
   predicted pixel).
3. **Exclusions** (section 3.3): white pixels belonging to the pin or to
   remembered decoys are cleared.
4. **Robot-body mask** (section 3.2): the pixels the robot's own arm, gripper,
   club and markers cover are cleared.
5. **Blobs.** External contours of the mask. Each is kept if:
   - its area is 6–20000 px²;
   - it's round enough, `4πA/P² ≥ 0.5` (only judged above 60 px², since small
     contours are too pixelated).

   The centroid comes from the image moments, the radius from `√(A/π)`. Blobs
   are sorted biggest first and at most 10 are tried.
6. **Depth.** The median of the valid depth readings (0.05–10 m) in a small
   patch at the blob's centre. The patch shrinks for small blobs, so it doesn't
   read the floor behind. At least half the patch must be valid. Parts of the
   robot are closer than the D435i's ~0.3 m minimum range and have no depth,
   so this rejects them.
7. **Size check.** A ball at depth `z` should have a radius of about
   `fx·R/z` pixels (R = 21.3 mm). The measured radius must be 0.4–2× that.
8. **Deprojection.** `x = (u−cx)·z/fx`, `y = (v−cy)·z/fy`, giving a point in
   the camera frame. The depth is of the ball's near surface, so the point is
   pushed back along the ray by one radius: scaled by `(d+R)/d`, where
   `d = |p|`.
9. **To the world.** The point is transformed with TF **at the image's
   timestamp** (falling back to the latest TF). While the head turns at
   1–2 rad/s, an image ~0.1 s old seen through the latest TF would be tens of
   centimetres off.
10. **Floor check.** The ball's centre must be −0.08…0.12 m above the floor.
    Also, the point mustn't be under the base (`robot_body.in_base`,
    `BASE_BOX`).

The result is a list of `Detection(x, y, z, u, v, radius_px, depth, frame)`.

**On top of single frames:**
- `detect_ball(near=, near_radius=)`: the candidate nearest an expected
  position, optionally only within a radius.
- `measure_ball(n)`: the median over n fresh frames; it needs the ball on more
  than half of them. It returns the median and the largest distance of any
  sighting from it (the spread).
- `ball_candidates(n)`: every candidate over n frames, clustered (10 cm) into
  places, with how many frames saw each place.
- `sole_ball`: the one place if there's exactly one, else None.

**The centred measurement** (`game/stroke.centred`). Off the picture's centre,
positions come out several centimetres wrong: R4's data showed ~7 cm too close
and 4–10 cm sideways at 20–37° off-axis and 1.7 m. So once a stroke has chosen
the ball, the head points straight at it (`head.look_at`) and `measure_ball`
runs again within 25 cm.

### 3.2 The robot-body mask

`perception/robot_body.py` (pure) and `ball_detector.robot_body_mask`.

1. **The body as capsules,** each a segment with a radius, in `base_link`:
   - the arm (4.5 cm radius);
   - the wrist and gripper;
   - the ArUco markers (spheres);
   - the club: its shaft from `link_grasp_center` down, and its head along the
     27 cm face, with the head's position from the club model and the wrist
     yaw.

   The arm and markers come from TF (robot_state_publisher knows the real joint
   angles). The club isn't in TF, so it's computed.
2. **Projected into the picture:** each capsule is sampled every centimetre,
   each sample projected with the camera intrinsics, and a disc drawn of the
   radius's pixel size there (+2 px).
3. **The mask** is the union of those discs. Its white pixels are cleared
   before blob finding.

`hidden_by_body(point)` says whether a ball at a given floor point would be
under the mask: at least 25% of the ball's projected disc masked. The approach
uses it to tell "hidden by the arm" from "gone".

### 3.3 Exclusions: the pin and decoys

An `Exclusion(x, y, heights, radii)` is an upright object given as a radius
profile against height. `_remove_excluded` works per pixel:
1. Place every white pixel with valid depth in 3D, in the detection frame.
2. Clear it if it's within the profile's radius at its height (interpolated),
   plus 1.5 pixel widths at its range.
3. Also clear the neighbours of cleared pixels (a 3×3 dilation): slivers at the
   object's edge often have slightly wrong depth.

**The pin's profile** (`pin_exclusion`): the base radius at the floor, the
ball-height radius at the ball's centre height, and the widest radius from
11.4 cm up. Following the real profile matters near the floor: a ball touching
the pin must keep nearly all its pixels.

**Decoys** (`perception/decoys.py`):
- **When they're learned:** whenever the real ball is known, every other
  ball-like place seen at the same time (more than 15 cm from the ball, more
  than 25 cm from the pin, merged within 5 cm) is remembered on the node for
  the rest of the run. That happens at a stroke's first look, in a look along
  the shot just before the downswing, and before each hit-check roll.
- **How they're excluded:** each becomes a short Exclusion, a 6 cm radius up to
  8 cm high. So they're ignored by every later detection: tracking, the look
  after a shot, the search and the next stroke.
- **Pin slivers:** ball-like things seen within 25 cm of the pin can't be
  excluded, because that would hide a ball resting against the pin. They're
  kept as pin slivers instead. The tracker ignores detections within 3 cm of
  one, and the hit judgement drops track points on one.

### 3.4 Pointing the head

`perception/head.py`. To look at a point `p` (in `base_link`), with the pan
axis at `a` and the tilt axis at `t` (both from TF):

```
pan  = atan2(py − ay, px − ax)                      (wrapped into the pan's range)
tilt = atan2(pz − tz, hypot(px − tx, py − ty))      (clamped)
```

The camera sits a few centimetres off the tilt axis, which this ignores: the
point lands within a few degrees of the image centre. `pixel_correction(u, v)`
gives the exact `(Δpan, Δtilt)` from a pixel.
- **`look_at`** is a blocking `move_to_pose`, then 0.5 s to settle.
- **`follow`** is the non-blocking version for tracking. It sends a goal at most
  every 0.25 s and only if it changed: the driver runs one goal at a time and
  rejects a new one within 0.2 s.

Head moves only happen in **position mode**. After a drive, the driver is
still in navigation mode, so callers switch first.

### 3.5 The pin

`perception/target_detector.py`. The pin is always within 0.5 m of where it's
expected (the course file, or `--target`).

- **Camera:**
  - White 3D points within 0.6 m of the expected position are binned on a 2 cm
    grid, and the densest spot is found.
  - The points there must form an upright, pin-sized object: they reach at
    least 20 cm up, start within 8 cm of the floor, and at least 30 of them.
  - It must also stand alone: a ring 10 cm outside its width may hold at most
    0.3× as many points. A wall carries on past the pin's width.
- **Lidar** (`/scan_filtered`, 17 cm up, where the pin is ~11 cm across): the
  returns near the expected position are split into clusters at gaps of 3 cm
  plus 1.5 beam spacings. A cluster of the right width (±5 cm) is the pin.
- **The far side:** both sensors only see the pin's near side. So each centre
  is pushed back from the sensor by **π/4 × the radius**, the mean depth of a
  cylinder's visible half.
- **Fusion:**
  - camera and lidar within 3 cm of each other: their average (`camera+lidar`);
  - only one of them: that one;
  - neither: the expected position (`config`).
- `measure_target` takes the median of n readings.

---

## 4. Tracking the ball and judging the hit

### 4.1 The Kalman filter

`perception/tracker.py`, `BallFilter`: a constant-velocity filter on
`s = (x, y, vx, vy)`.

- **Predict** over `dt`:
  ```
  F = [[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1]]
  s ← F s
  P ← F P Fᵀ + g gᵀ q
  ```
  where `g = (dt²/2, dt²/2, dt, dt)` (per axis) and `q = ACCEL_SIGMA²`
  (3 m/s²). The acceleration noise is that big because bounces are sudden.
- **Update** with a detection `z = (x, y)` of noise σ:
  ```
  H = [[1,0,0,0],[0,1,0,0]]
  ν = z − H s
  S = H P Hᵀ + σ² I
  ```
  The detection is **gated**: rejected if `νᵀ S⁻¹ ν > 13.8` (χ², 2 degrees of
  freedom, 99.9%). Otherwise `K = P Hᵀ S⁻¹`, `s ← s + K ν`,
  `P ← (I − K H) P`.
- **Each detection's noise** depends on the head's motion (R1: the jumps grew
  with the head's speed):
  ```
  σ = POS_SIGMA + HEAD_MOTION_SIGMA · |head speed| · range
    = 0.02 + 0.031 · |ω| · r
  ```
  `ω` is the head's joint speed from `/joint_states` at that frame.
  `scripts/analyze_tracks.py` fits `HEAD_MOTION_SIGMA` from logged tracks.
- **Timing:** each point is timed by its image's timestamp, not when it was
  processed (`image_time`).

### 4.2 The tracking loop

`run_tracker(frames, start, ...)`: pure, so the tests feed it synthetic frames.
`track_shot` wraps it with the camera.

1. For each new colour frame, detect the ball:
   - inside the ROI round the predicted pixel;
   - or in the whole image after 3 misses in a row;
   - ignoring remembered decoys and pin slivers;
   - ignoring anything further than `max_reach` from the start (the shot's
     calibrated roll + 0.5 m).
2. **The first detection** within 4 m of the start starts the filter, with a
   large velocity uncertainty (3 m/s): by the first frame the ball may already
   be moving.
3. **Re-acquiring:** a detection the gate rejects is kept. Three rejected
   detections in a row that agree with each other (at most 5 m/s apart) restart
   the filter there. That catches a bounce or a sharp turn the model missed.
4. **The head follows** the filter's position, but only once the arm has
   stopped (`head_ready`; section 10).
5. **Stopped:** the last 1.5 s hold at least 3 detections spread over at least
   1 s, all within 3 cm of their mean. That's sized for the robot's 2.5–3.5
   detections a second, and only after the ball has moved 5 cm (or 3 s have
   passed). The rest position is their mean.
6. **Lost:** after the ball has moved, it hasn't been seen for
   `max(1.5 s, time to stop + 1 s)`. The predicted rest is the last sighting
   plus `v²/(2a)` along the filter's velocity, with `a = DECEL`, capped at 6 m
   and at `max_reach` from the start.
7. **Timeout** after 30 s.

The result is a `Track(status, points, last_seen, last_velocity,
predicted_rest, duration, head)`. `head` holds each point's head angles and
speeds, for the logs.

**When tracking starts.** `game/stroke.py` starts `track_shot` in a thread
**the moment the wrist passes the ball**: `arm.move_and_measure(on_pass=(0,
fn))` fires when consecutive `/joint_states` samples straddle yaw 0. That
matters because the downswing only counts as finished at the end of the
follow-through, plus a settle. R4's tracking began ~2 s after impact, by which
time the ball had rolled 0.7–1.9 m.

### 4.3 The hit judgement

`game/hit.py`, `judge(track, pin, shape, found_after, slivers)`:

- **The touching distance:**
  `touch = d_pin(ball height)/2 + R_ball + 1 cm`, about 7.4 cm from the pin's
  axis to the ball's centre.
- **Smoothing:** the path is a running median of 3 points (x and y
  separately). At the ends the window shifts so it's still 3 points long, so
  the first and last points are smoothed too.
- **Closest approach:** the smallest distance from the pin to the path's
  segments. A segment faster than 3 m/s is a jump between two different
  things, so only its end points count.

**HIT if any of:**
1. the path (at least 3 points) passes within `touch`;
2. the path turns by more than 35° at a point within 15 cm of the pin, with
   at least 4 cm of path either side: it bounced off;
3. the ball was seen at rest within `touch`;
4. it was lost within 15 cm of the pin while heading into it (velocity · (pin −
   position) > 0), and the look afterwards didn't find it anywhere.

**MISS** if it was seen at rest more than `touch + 12 cm` from the pin.
**UNSURE** otherwise.

A track that was lost or timed out gets a look afterwards (the search, without
driving: section 11). If the ball is found, that position is the rest.
`check_hit` asks the person (y/n) on UNSURE.

---

## 5. The world model: the obstacle grid

`world/obstacles.py`, `ObstacleGrid`: a 5 cm grid in the world frame with two
boolean layers.
- **static:** map walls (cells ≥ 65 in `/map`, as Nav2's map server). Never
  cleared.
- **seen:** lidar marks, each with the time it was last seen. Returns beyond
  5 m aren't marked (too sparse).

**Updating** (`ObstacleMap`, every 0.5 s):
1. The latest `/scan_filtered` is transformed into the world frame.
2. Its returns are marked (`add_points`).
3. Every beam clears the cells it passed through, except its end
   (`clear_rays`), so a moved obstacle disappears.
4. Marks not seen for 120 s are dropped.

The ball is below the lidar and is never marked.

**Queries:**
- **`distance_field`:** OpenCV's L2 distance transform of the free cells, times
  the resolution: metres from each cell to the nearest obstacle. It's cached
  until the grid changes, and almost every other query is built on it.
- **`is_free(x, y, r)`:** that distance is at least `r`.
- **`segment_clear(a, b, r)`:** `is_free` at half-cell steps along the segment.
- **`normal(x, y)`:** the gradient of the distance field, normalised. It points
  away from the nearest obstacle and is used for bounces.
- **`ray_cast(start, angle, r)`:** steps along a ray by the clearance until a
  disc of radius `r` would touch something. Returns the distance, the point and
  the normal there.
- **`ignore_disc(x, y, r)`:** clears a disc, to leave the pin out.

**The distance to the pin by ball path** (`game/feasibility.distance_field`):
Dijkstra over the grid's free cells.
- **The graph:** 8-connected, with edge costs `res·√(dr²+dc²)`. A cell is
  usable if the ball fits there: distance ≥ R_ball + half a cell.
- **The seeds** are the cells within the pin's touching distance.
- **The result** is how far the ball would have to roll to reach the pin from
  any cell, round obstacles. A cell the ball can't reach from is infinite.

`perception/ball_search.obstacle_grid` builds the grid a stroke plans on: the
map (on the course) plus 1.5 s of lidar.

---

## 6. The shot model and the ball's roll

### 6.1 Wrist speed to roll distance

`game/shot_model.py`, `ShotModel`, loaded from `config/swing_calibration.yaml`
(written by `scripts/calibrate_swing.py`).

- **Distance:**
  - **with a table** (the median roll at each calibrated speed, made
    non-decreasing by pooling adjacent violators): linear interpolation. It's
    flat beyond the fastest speed and scales linearly to 0 below the slowest;
  - **without one:** `d = k · speed^power`, fitted by least squares on
    log d against log speed, with the power kept within a range.

  R2 needed the table: the roll flattens at ~1.77 m above 2 rad/s, which no
  power law follows.
- **The inverse** `speed_for_distance(d)`: the **slowest** speed that reaches
  `d`, clamped to the calibrated range (0.6–2.5 rad/s).
- **Noise** `sample(speed, rng)`:
  ```
  distance  = d(speed) · (1 + N(0, distance_sd))     distance_sd = 3.4 %
  direction = direction_bias + N(0, direction_sd)     bias 12.2° left, sd 3.2°
  ```
  The direction is relative to the robot's heading.
- **`decel`** (0.169 m/s² on the test carpet) is fitted from each tracked
  roll's distance against time.

The ball doesn't leave along the robot's heading: the club stays in contact
through an arc. So the bias is built into where the robot stands (section 8).

### 6.2 Simulating a roll

`game/ball_model.py`, `simulate(grid, start, velocity, target, ...)`:
- **Launch speed:** `v0 = √(2·decel·d)`. That's the speed that rolls exactly
  `d` at that constant deceleration.
- **Each step:**
  - **Length:** at most 10 cm, at least 1 cm, at most the clearance to the
    nearest obstacle or the pin, and at most the distance left to stop
    (`v²/2a`).
  - **Slowing:** `v' = √(v² − 2·a·step)`, and the time is
    `2·step/(v + v')`.
  - **The pin:** if the step's segment passes within the pin's radius + the
    ball's, it's a hit. The roll stops at the first touch, found by solving
    for where the line meets the circle.
  - **Obstacles:** if the new position would be inside one (distance < R_ball),
    it bounces. The velocity is reflected about the grid's normal there,
    `v ← v − 2(v·n)n` (only if it's moving into the obstacle), and scaled by
    the restitution (0.6). At most 20 bounces.
- **The end:** below 1 cm/s, or after 60 s.

It returns a `BallPath(points, rest, hit_target, closest, contacts, time)`.
The planner simulates on a copy of the grid with the pin's cells cleared
(`PIN_IGNORE`, 9 cm), because the pin is the target, not a wall.

---

## 7. Shot planning: directions, speeds, stances

`game/shot_planner.py`, `plan_shot(grid, ball, target, model, ...)`. Pure; it
takes under 1 s.

### 7.1 Stances

`game/feasibility.stance(grid, ball, direction, bias, arc_grid)` checks
whether the robot can play the ball in `direction`.

1. **The shot pose** (section 8.1): where the base must be for the club head to
   be on the ball at impact, facing `direction − bias`.
2. **Three poses** along its heading: the shot pose, the pre-impact pose
   (20 cm back) and the staging pose (50 cm back). Each must be free by
   `ROBOT_RADIUS + 5 cm`. The straight line from staging to the shot pose must
   be clear by `ROBOT_RADIUS`: the precise approach drives along it.
3. **The swept arc** (`arc_points`). In `base_link`, the wrist is at
   `(hx, −(ARM_END_OUT_AT_NO_EXTENSION + e))` and the club's reach is
   `wrist_y − hy`. Points are sampled at every 5° of wrist yaw `a`, from the
   backswing (−1.57) to the follow-through (1.0) + 15°, and at every 5 cm of
   radius `r`, from 10 cm out to `reach + 13.5 cm (half the putter head) +
   10 cm`:
   ```
   point = wrist + (r·sin a, −r·cos a)
   ```
   transformed to the world. Any point within 3 cm of an obstacle on
   `arc_grid` blocks the stance.
4. **The pin** is left out of the arc check: `arc_grid = without_pin(grid,
   pin)` clears 16 cm round it. Otherwise, within ~0.6 m of the pin the
   follow-through's sweep covers it and nothing could be aimed at it. The base
   checks still use the full grid.

### 7.2 The search

1. **Directions:** the direct line to the pin, then every 5° round the ball.
   Each is kept if the ball has a free run of 30 cm (`ray_cast` of a
   ball-sized disc) and its stance is ok.
2. **Speeds:**
   - six, evenly over the calibrated range;
   - on the direct line, also `speed_for_distance(distance to the pin +
     OVERSHOOT)`, with `OVERSHOOT` 0.4 m, so a near miss doesn't stop short.
3. **Evaluation** of each (direction, speed), with 16 launches in the coarse
   pass:
   - **Sampling:** `(d, dir)` from the model's noise. The launch angle is
     `direction + (dir − bias)`: the stance already allowed for the mean bias,
     so only its spread is added.
   - **Rolling:** `simulate` on the pin-free grid.
   - **A hit** counts towards P(hit).
   - **A miss** is valued by `rest_value`: minus its by-ball-path distance to
     the pin (section 5), minus 1 m if it ends within 15 cm of an obstacle
     (probably unplayable), or −10 m if the pin can't be reached from there.
   - **The score:**
     ```
     score = P(hit) · W_HIT + (1 − P(hit)) · mean(miss values)       W_HIT = 6 m
     ```
     A shot that can't score is still worth playing if it leaves the ball
     close. That's a lay-up. Lay-ups round obstacles and bank shots come out of
     the same search, because the misses' value is by ball path.
4. **Refinement:** the 4 best of the coarse pass (at least 10° apart) are tried
   at ±4° in 1° steps and three speeds (the seed's, ±half a speed step), with
   48 launches each.
5. **The result:** the 5 best (at least 6° apart) as `Plan(best, top, reason,
   evaluated, seconds)`. Each `Candidate` carries its direction, speed,
   P(hit), score, the misses' mean value, the simulated rests, the stance and
   the mean rest. The fallbacks are different shots, so if one stance's drive
   fails, the next isn't the same spot.
6. **No stance anywhere:** the ball is "stuck". With `force=True` (which the
   stroke uses) the planner keeps every direction with a free run, or failing
   that every direction, with their stances as they are, and plans those
   ("forced shot"). The pre-swing check still stops a swing that would really
   hit something.

**A known quirk:** close to the pin, every speed may score P(hit) = 1, and
then the first one wins, which can be a fast one. R6's winning putt was
2.31 rad/s from 17 cm.

`scripts/plan_shot.py` runs the planner offline on a box layout or on a saved
`obstacles.npz` from a run, and draws the plan.

---

## 8. Orientation and paths: where to stand and how to get there

### 8.1 The shot pose

`game/shot.shot_pose_for(ball, direction, head, bias)`. The robot must face
`ψ = direction − bias`. The club head at impact is `head = (hx, hy)` in
`base_link` (about 0.7 m to the right of the base). So the base must be at:

```
base = ball − R(ψ) · head
     = (bx − (cos ψ·hx − sin ψ·hy),  by − (sin ψ·hx + cos ψ·hy)),   yaw ψ
```

**Moving back along the heading** (`back_along(pose, d)`, which subtracts
`d·(cos ψ, sin ψ)`) gives:
- **the pre-impact pose,** 20 cm back: where the approach lines up, because the
  robot's body hides the impact spot from the camera;
- **the staging pose,** 50 cm back: where the rough drive goes. From there the
  ball is ahead and to the right, in the camera's view.

`staging_problem` refuses a staging pose that isn't 32 cm clear of obstacles
or that would put the base on the ball.

### 8.2 The drive to staging

`game/shot.drive_to_staging`. Every drive first goes through
`navigation/drive_guard.require_safe_arm`: the club must be tucked or stowed,
or it's tucked first.

**`navigation/odom_drive.go_to`** (the test room's default) drives on wheel
odometry, with no map or planner.
- **The route** (`route`): straight to the goal, unless that segment passes
  within `AVOID_RADIUS = ROBOT_RADIUS + 0.2 m` of the ball. Then it goes
  through one waypoint beside the ball, offset by `AVOID_RADIUS + 0.25 m`
  perpendicular to the start-goal line, on the side away from the ball.
- **The controller** (`_drive_to_point`, 20 Hz):
  - **Heading error** `e = angle_diff(atan2(Δy, Δx), yaw)`.
  - If `|e| > 0.12 rad`, it turns in place (`ω = 1.5·e`, clamped).
  - Otherwise it drives at `v = 0.6 · distance` (clamped) with `ω = 1.5·e`.
  - It's at the point within 4 cm, then turns to the final yaw (within 2°).
- **Obstacles:** `goal.path_blocked` checks the lidar's returns in a stop zone
  ahead (or behind when reversing). If something's there, the robot waits;
  after 10 s it gives up. There's no avoidance otherwise. 90 s timeout.

**Nav2** (`navigation/goal.go_to`; the course, or `--driver nav2` in the test
room with `use_map:=false`):
- **The goal** is a `navigate_to_pose` action.
- **The planner** plans on the global costmap.
- **The controller** is Regulated Pure Pursuit (`config/nav2_params.yaml`).
- **Tolerances:** 0.15 m and 0.25 rad.

The ball is invisible to Nav2's sensors: it's below the lidar and below the
point cloud's minimum obstacle height. So during the drive,
`navigation/ball_obstacle.py` publishes it as a small point cloud on
`/ball_obstacle`, at 2 Hz, 3 cm high, with points 3 cm round the centre. Both
costmaps' obstacle layers read that topic, and inflation keeps the robot's
centre at least its radius from the ball. `set()` waits 1.5 s for the costmaps
to take it in.

### 8.3 Re-measuring and re-aiming

After the drive, `stroke.remeasure_ball` measures the ball again from staging,
about 1 m away and more accurate than the first look. It must be within 30 cm
of the first look, or be the only ball-like thing in view.

`stroke.reaim(far, close, pin, direction, speed, p_hit)` corrects the plan for
the ball's new position:
- **A shot at the pin** (P(hit) ≥ 0.2) keeps its small planned offset from the
  pin's line, measured from the new ball position. Its speed is re-solved for
  the change in distance, if that's more than 5 cm.
- **A lay-up** aims at the same landing point
  (`far + roll·(cos dir, sin dir)`), from the new position, with the speed for
  the new distance.

If the ball moved more than 25 cm, or the re-aimed stance is blocked, the shot
is planned again from the new position.

---

## 9. The precise approach

`navigation/approach.py`, `align(node, shot_yaw, frame, ball_hint)`. Nav2
stops within 15 cm and 14°; a putt needs about 1° and 1 cm. Every move is a
relative base move in position mode: `translate_mobile_base` /
`rotate_mobile_base` through `move_to_pose`. There's no velocity controller to
tune, and odometry is accurate over moves this short.

**Each iteration** (at most 12):
1. **Look.** Measure the ball in `base_link` (median of 5 frames, 0.5 s after
   the last move):
   - the first look takes a ball within 40 cm of the hint;
   - later looks take one within 15 cm of where the last look plus the moves
     since put it.
2. **Plan one correction** (`plan_correction`, pure), in this order:
   1. **Heading:** if the odometry yaw error is over 0.5°, rotate (at most 30°
      per move). Turning about the base keeps the ball's distance, so it's
      always safe.
   2. **Side:** the errors are
      ```
      along = ball_x − (hx(e) + 0.2)
      side  = ball_y − hy(e)
      ```
      for the club head at extension `e`. If `|side| > 1 cm`, choose the
      extension `e = (ball_y − ay)/by` that puts the head level with the ball.
      If that's outside 0.10–0.45 m, **sidestep** instead: move the base
      sideways so the ball is at the middle of the range.

      The arm itself doesn't move: it stays tucked while the robot looks (R3:
      an extended arm hid the ball). The swing sets the extension.
   3. **Along:** if `|along| > 1 cm`, translate forward or back by `along` (at
      most 30 cm per move).
   4. Otherwise: **done**.
3. **Safety checks** on every move:
   - **Clearance:** the closest the ball comes to the base's centre along the
     move (`path_clearance`, the point-to-segment distance) must stay ≥ 45 cm.
   - **Travel:** the base may not end up more than 80 cm from where the
     approach started.
4. **The blind move.** When done, drive 20 cm straight forward on odometry, so
   the club head is on the ball, and record how far odometry says it went.

**When the ball isn't seen where it should be:**
- **Hidden by the robot's body:** the last translate brings the ball in under
  the tucked arm. If `hidden_by_body(predicted)`, the look uses the
  **predicted** position: the last sighting carried through the odometry since
  then (`predict_ball`, a 2D transform from the pose then to the pose now).
  That's allowed while the base has moved at most 40 cm since the last
  sighting.
- **Exactly one ball-like thing elsewhere in view:** it's trusted as the ball.
- **Otherwise:** the approach ends ("the ball isn't where it should be")
  rather than chase something.

Every look and move is kept in `AlignResult.steps`, for the log.

---

## 10. The swing and the pre-swing check

### 10.1 The swing

`manipulation/swing.py`, `swing(node, check, speed, extension, before_downswing,
at_impact, after_downswing)`:

1. **`get_ready`**, from the tucked pose (lift at the top, wrist inside):
   1. Extend the arm to the approach's extension.
   2. Turn the wrist to the backswing side (−1.57) **while the club is still
      high**.
   3. Lower the lift to `LIFT_HEIGHT`, which puts the gripper tip at 38.5 cm
      and the club head about 1.5 cm off the carpet.

   The club never comes down where the ball is.
2. **`check()`** (section 10.2), with the club lowered. If it fails, the club
   rises and tucks without hitting.
3. **`before_downswing`:** the stroke aims the head 1 m ahead along the shot
   and looks for decoys there.
4. **`downswing`:** a single wrist-yaw goal to `IMPACT_YAW` (1.0 rad) at the
   planned velocity, sent non-blocking. `/joint_states` is sampled at 200 Hz
   until the wrist arrives (within 0.05 rad).
   - **The samples** give the peak speed and the speed at impact (interpolated
     where the yaw passes 0). They're logged, so the speed actually reached is
     known.
   - **`at_impact`** fires when the yaw passes 0: the stroke starts tracking in
     a thread there.
   - The requested speed is clamped to 0.2–3.0 rad/s. The wrist's real top
     speed is ~2.5.
5. **`after_downswing`:** the stroke releases the head (`head_ready`) and waits
   for the track.
6. **`follow_through`:** raise the club and tuck it.

**Why the head waits:** the driver runs one goal at a time, so a head goal
sent while the wrist is moving cuts the wrist's move short. The tracker only
starts moving the head after the downswing returns. Until then it watches from
where `before_downswing` aimed it.

**The basket.** `manipulation/arm.clamp_to_limits` keeps every arm goal clear
of the basket on the robot's back: no lift below `MIN_LIFT` (0.86 m) unless the
swing allows lower once the arm is out. **The tuck** (`arm.tuck`): lift to the
top first, then the extension, then the wrist inside in one rotation.

### 10.2 The pre-swing check

`game/preswing.check(result, club, lidar_points, from_yaw, to_yaw, club_yaw,
pin_base)` runs with the club lowered, just before the downswing. It looks for:
1. **A bad approach:** `not lined up`.
2. **The ball moved:** the approach's final error, `hypot(along, side)`, must
   be within 2 cm.
3. **A wrong blind move:** odometry's distance must be within 1 cm of the
   20 cm asked.
4. **Something in the swing arc,** from the lidar, in `base_link`:
   - **The angle of each return** from the wrist:
     `atan2(px − wx, −(py − wy))`, measured like the wrist yaw (0 = straight
     out to the right).
   - **The area checked:** returns between 10 cm and the reach + 13.5 cm +
     10 cm from the wrist, and from **the club's measured angle** round to the
     follow-through + 15°. Behind the club's line is out of the downswing's
     way.
   - **The club's own returns are ignored:** within 10° of the club's angle,
     or within 4 cm of its line (its shaft, where it crosses the lidar's
     height).
   - **The pin's returns are ignored:** within 16 cm of the pin (`pin_base`),
     as in the planner.

If the arc is blocked, the stroke:
1. tucks;
2. adds 1.5 s of the lidar's view from where it stands to the map
   (`stroke.refresh_grid`);
3. plans again, at most twice.

---

## 11. Finding the ball again: the search

`perception/ball_search.py`, `find_ball_from_hint(node, hint, frame, ...)`.

**The hint** is built from the track (`hint_from_track`):
- **rest:** the predicted rest;
- **last seen:** the last sighting;
- **spread:** `max(0.3 m, 0.3 × the distance from the last sighting to the
  rest)`. The longer the ball rolled unseen, the wider the search.

The stroke falls back to the planned rest if the track's rest is out of the
shot's reach.

**In order:**
1. **Look at the hint's points** (`search_points`):
   - the rest;
   - half way back to the last sighting (if that's further than the spread);
   - 6 points on a ring of radius = spread round the rest.

   A point is looked at only if it's within 3.5 m and in line of sight on the
   obstacle grid (`visible`). For each, the head turns to it and the ball must
   be seen on all 3 frames.
2. **Drive to a viewing spot** if none of the points is visible
   (`navigation/viewpoint.choose_viewpoint`):
   - **Candidates:** rings 1.0–2.5 m round the hint, every 0.25 m and 10°.
   - **A spot must be:** free by the robot's radius + 10 cm, in the robot's
     reachable free area (a connected-components flood fill), with a clear
     line of sight to the hint (ending 5 cm short, since the ball may be
     against a wall). With odometry driving, it also needs a straight path.
   - **The score:**
     ```
     1.0 · drive distance + 1.5 · |range − 1.5 m| + 0.5 · distance from the last sighting
     ```
     The lowest score wins. It stays put if where it is already works.
   - **Then** it drives there (club tucked) and looks again.
3. **Sweep:**
   - **The head** pans right to left from −1.6 rad (90° right) to 1.5 (86°
     left), in at most 0.8 rad steps (the camera's field of view is ~69°, so
     views overlap), at three tilts (−1.1, −0.75, −0.45: near, mid and far
     floor).
   - **A hit must be confirmed:** seen on 3 of 3 frames, within 15 cm.
   - **Then the base:** the base turns 90° and the head sweeps again, up to a
     full circle.
4. **Ask the person** to put the ball in view.

The look after a shot (`hit.look_after`) uses the same search, without
driving or turning the base, so the robot keeps watching the pin.

---

## 12. Game control

**A stroke** (`game/stroke.play_stroke`): the steps in the README's section
1.3. `_attempt` runs one try at a plan:
1. the drive to staging, falling back to the next candidate if a drive fails;
2. the re-measure and re-aim;
3. the approach;
4. the swing.

The re-plan loop round `_attempt` handles a blocked swing arc. A stroke returns
`StrokeResult(result, ball, hint, reason)`, where `result` is one of `hit`,
`miss`, `unsure`, `stuck`, `not found`, `failed` or `lined up` (a dry run).
The tuck at the end always runs.

**A game** (`game/play.play_game`) loops strokes. `next_step(result, hint,
fails, ask)` is the pure decision:
- **hit:** done.
- **miss or unsure:** the next stroke, from the hint.
- **stuck:** the next stroke, looking in view.
- **not found:** ask the person (or stop without one).
- **failed:** retry, and stop after 3 in a row.
- **`--max-strokes`** ends it too.

On the course, `_localized` runs `navigation/localization.check` before every
stroke, asking once for a new 2D Pose Estimate if it fails.

**The localization check** (`navigation/localization.py`):
1. Take one lidar scan.
2. Place it with **AMCL's pose** (plus the lidar's mount offset) on the map's
   distance transform.
3. Measure the fraction of returns (up to 8 m) within 10 cm of a wall.

Furniture isn't on the map, so this never reaches 100%; lost is single digits.
It passes when:
- at least **40%** of the returns are on walls;
- AMCL's own position standard deviation is ≤ 0.25 m;
- its yaw standard deviation is ≤ 10°.

AMCL can be confidently wrong, so the wall fraction is the test that matters.

---

## 13. Infrastructure: logging, ROS helpers, the simulator

**Running a script** (`ros_utils.run_node`):
1. Create a HelloNode, which connects to the driver and starts its own spin
   thread.
2. Wrap its logger in a `QuietLogger`.
3. Run the script's function.

The QuietLogger writes every line to `output/logs/<time>_<script>.log`, and
only passes the non-routine ones to the terminal. The routine lines are matched
by `ros_utils.QUIET`: `move_to_pose:`, `Moving:`, per-blob `find_ball:`, and so
on.

**The log record** (`game/record.py`, `GameRecord`):
- **`output/games/<time>_<kind>/game.json`:**
  - the arguments, the settings, the config files' text and the git commit;
  - per stroke: every step's data (`stroke()`, `update()`), events, pictures,
    obstacle grids (`.npz`), the track, extra JSON;
  - every help request and its answer;
  - the result.
- **`capture_logs`:** copies every log line to `log.txt`. It calls the real
  logger from a separate line per level, because rclpy keys a logger call by
  its source line and refuses a different severity from the same line.
- **`start_trace`:** writes `trace.csv`: the pose (world and odom), the
  driver's mode and the arm and head joints, 5 times a second, from a thread.
- **`guard`:** records a Ctrl-C or an exception with its traceback.
- **Writing:** `game.json` is rewritten after every change, so a crash keeps
  everything up to then.

**Asking a person** (`game/help.py`):
- **`prompt`:** logs the question as a warning and reads stdin in a thread,
  repeating the question every 30 s.
- **`ask_for_help`:** first stops the base and tucks the club.
- **No answer:** a closed stdin returns None, so callers can stop instead of
  waiting forever.

**The simulator** (`devtools/sim/`, `scripts/sim_run.py`) runs any script
unchanged against a simulated robot and room.
- **The node:** `FakeHelloNode` replaces HelloNode, with joints that move at
  set speeds, the driver's one-goal-at-a-time rule, and modes.
- **Sensors:** a rendered camera (colour and aligned depth, including the
  robot's arm and club, and a white wrist label), a ray-cast lidar, and a TF
  tree that answers for past times.
- **Physics:** the ball rolls, bounces and touches the pin. Club strikes follow
  the calibration (`use_calibrated_swing`).
- **Navigation:** a fake Nav2 (A* on a 5 cm grid, stopping within Nav2's
  tolerance), and a fake AMCL and map for the course mode, with an error that
  can be set.
- **The person:** a simulated person answers prompts.
- **Scenarios:** `devtools/sim/scenarios.py`; details in
  [simulator.md](simulator.md).

`tests/test_sim.py` runs whole strokes and games in it.

---

## 14. Tuning constants

The ones most likely to need changing, and what they trade off:

| Constant | Module | Value | Effect |
|---|---|---|---|
| `table`, `direction_bias`, `decel` | `config/swing_calibration.yaml` | R2's | Everything about where shots go. Recalibrate on a new floor (R5/R6 long shots rolled ~2.2 m against 1.77 m) |
| `W_HIT`, `OVERSHOOT` | `game/shot_planner.py` | 6 m, 0.4 m | How much a hit is worth against leaving the ball close; how hard direct shots are hit |
| `COARSE_STEP`, `N_COARSE`, `N_FINE` | `game/shot_planner.py` | 5°, 16, 48 | Planning resolution against time |
| `SWEEP_REACH_MARGIN`, `SWEEP_ANGLE_MARGIN`, `CLUB_MARGIN` | `game/feasibility.py` | 0.10 m, 15°, 0.03 m | How much room the swing needs (bigger = safer, fewer stances) |
| `PIN_ARC_IGNORE` | `game/feasibility.py` | 0.16 m | How much round the pin the swing may sweep |
| `STAGING_BACKOFF`, `PRE_IMPACT_AHEAD` | `game/shot.py` | 0.5 m, 0.2 m | How far back the rough drive stops; how far the blind move goes |
| `YAW_TOL`, `ALONG_TOL`, `SIDE_TOL` | `navigation/approach.py` | 0.5°, 1 cm, 1 cm | Lining-up accuracy against the number of moves |
| `MAX_TRAVEL`, `MIN_BASE_TO_BALL` | `navigation/approach.py` | 0.8 m, 0.45 m | The approach's safety limits |
| `HEAD_MOTION_SIGMA`, `GATE`, `ACCEL_SIGMA` | `perception/tracker.py` | 0.031, 13.8, 3 m/s² | How much the tracker trusts detections while the head turns, and what it rejects |
| `STOP_TIME`, `STOP_MIN_POINTS`, `STOP_DIST` | `perception/tracker.py` | 1.5 s, 3, 3 cm | When a ball counts as stopped |
| `HIT_MARGIN`, `DEFLECT_ANGLE`, `MISS_DISTANCE` | `game/hit.py` | 1 cm, 35°, 12 cm | How readily a HIT or MISS is called instead of UNSURE |
| `WHITE_LOWER/UPPER`, `SIZE_RATIO_*`, `MIN_CIRCULARITY` | `perception/ball_detector.py` | S ≤ 30, V ≥ 200; 0.4–2; 0.5 | What counts as a ball |
| `AVOID_RADIUS`, `WAYPOINT_RADIUS` | `navigation/odom_drive.py` | 0.47 m, 0.72 m | How wide odometry driving goes round the ball |
| Nav2 speeds, tolerances, inflation | `config/nav2_params.yaml` | | Nav2's driving (restart T1 after changing) |
| `MONADNOCK` | `robot_specs.py` | False | The Monadnock robot's wrist and claw offsets |
