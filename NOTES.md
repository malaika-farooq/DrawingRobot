# Drawing Robot - study notes (for the demo Q&A)

All line numbers refer to `main.py`. Open the file next to this one.

---------------------------------------------------------------------

## 1. The big picture (30-second answer)

* It is a **Cartesian (XY) plotter** with a lifting pen (Z). Not a rotating arm:
  X motor slides the paper plate, Y motor slides the pen carriage, Z motor lifts the pen.
* We turn each **polygon corner (x, y) in mm** into **motor target angles in degrees**
  using a **ruler-calibrated scale** (degrees per mm).
* A line between two corners is cut into **~3 mm steps**. For every step both motors are
  told to move at **speeds chosen so they arrive at the same moment**. That is what makes
  diagonals straight.
* **Homing** against two touch sensors gives us a repeatable zero, so (0,0) is always the
  same physical corner of the 15 x 10 cm drawing area.

Program flow (`main()`, line 334):
`home()` -> wait for CENTER -> `draw_polygon(POLYGON)` -> `move_to(0,0)` (park) -> beep.

---------------------------------------------------------------------

## 2. Hardware and how we "read" it

| Part | Port | Code | Reading / command |
|---|---|---|---|
| X motor (large) | B | line 39, 113 `mx` | `mx.angle()` degrees, `mx.run_target(...)` |
| Y motor (large) | A | line 40, 114 `my` | same |
| Z motor (medium, pen) | C | line 41, 115 `mz` | same |
| X touch sensor | S3 | line 42, 116 `touch_x` | `touch_x.pressed()` -> True/False |
| Y touch sensor | S4 | line 43, 117 `touch_y` | same |

* **Motor encoder**: every EV3 motor has a built-in rotation sensor. `motor.angle()`
  returns how many degrees the shaft has turned since the last `reset_angle()`. This is
  the only position information we have for X, Y and Z.
* **Touch sensors**: used only for homing (finding zero). They are *not* used while drawing.
* **Directions** (lines 46-48): `Direction.CLOCKWISE / COUNTERCLOCKWISE` just decides which
  way positive degrees go. X is flipped so that "negative" runs toward the X sensor.
* **No feedback of the pen position itself.** We know motor angles, and calibrate angle ->
  mm. If a gear skipped, the code would not notice (open loop on the machine, closed loop
  on the motor).

---------------------------------------------------------------------

## 3. Units and calibration  (lines 27, 50-62)

* We **do not trust gear maths**. We moved each axis a known number of degrees and measured
  the real distance with a ruler:
  * X: 720 deg moved the pen **75 mm** -> `X_DEG_PER_MM = 720 / 75 = 9.6` (line 56)
  * Y: 300 deg moved the pen **75 mm** -> `Y_DEG_PER_MM = 300 / 75 = 4.0` (line 57)
* So **mm -> degrees** is just `degrees = mm * DEG_PER_MM` (used at lines 177-178).
* Drawing area: `X_MAX_MM = 150`, `Y_MAX_MM = 100` (lines 61-62) = the required 15 cm x 10 cm.
* Polygon input units (line 27): `POLYGON_UNIT_MM = 10` means the points you type are in
  **cm**; set to `1` for mm. `draw_polygon` multiplies by it (line 321). Inside the program
  everything is mm.

---------------------------------------------------------------------

## 4. Homing / how we know where (0,0) is  (lines 238-303)

Why: the encoder only knows *relative* movement. We need a physical reference.

`home()` (line 275):
1. **Pen** (279-284): assume the pen is resting on the paper at program start, call that
   angle 0 (`mz.reset_angle(PEN_TOUCH_ANGLE)`), then lift it.
2. **`home_xy()`** (238): start X and Y moving toward their sensors **at the same time**
   (`run(direction * speed)`, line 256). Loop every 10 ms (line 257-272): when an axis's
   `pressed()` is True, `brake()` it immediately (line 263) and mark it done. If an axis
   travels further than its track + 15 mm without a hit, `home_failed()` (line 226) stops
   both motors (safety).
3. **Reset angles to 0** (287-289) -> this is our origin. `pos_x, pos_y = 0, 0`.
4. **Back off 3 mm** (290-301) so the switch is released, both axes together, then reset the
   angles to 0 again. So (0,0) is 3 mm off each switch (plus `X_ORIGIN_MM`, `Y_ORIGIN_MM`
   if you ever shift the area).

`pos_x`, `pos_y` (lines 119-120) = the code's own record of where the pen is (in mm).

---------------------------------------------------------------------

## 5. HOW THE MOTORS ARE SYNCED FOR DIAGONALS  (lines 168-187)  <- most likely question

```
def _step_to(x, y, speed_mm_s):          # line 168
    dx = x - pos_x ; dy = y - pos_y      # 171-172  how far each axis must go (mm)
    dist = sqrt(dx*dx + dy*dy)           # 173      length of this little step (mm)
    t = dist / speed_mm_s                # 176      time the step must take (s)
    tx = x * X_DEG_PER_MM                # 177      ABSOLUTE target angle for X (deg)
    ty = y * Y_DEG_PER_MM                # 178      ABSOLUTE target angle for Y (deg)
    vx = max(abs(dx)*X_DEG_PER_MM / t, 10)   # 179  X speed so it covers dx in time t (deg/s)
    vy = max(abs(dy)*Y_DEG_PER_MM / t, 10)   # 180  Y speed so it covers dy in the SAME time t
    mx.run_target(vx, tx, Stop.HOLD, False)  # 182  start X, do not wait (False)
    my.run_target(vy, ty, Stop.HOLD, False)  # 184  start Y, do not wait
    wait_both(tx, ty)                        # 185  wait until BOTH are finished
```

The idea: **both axes get the same travel time `t`, so each axis's speed is proportional to
how far it has to go**. If X must go twice as far as Y, X runs twice as fast. They start
together and finish together, so the pen moves along the straight line between the two
points.

Key details to say out loud:
* `run_target(speed, target_angle, then, wait)`: move the shaft to a **target angle** at a
  given speed. The EV3's built-in motor controller (PID) does the actual driving.
* `wait=False` (lines 182, 184) is what lets X and Y run **in parallel**. Then
  `wait_both()` (line 140) blocks until both have arrived.
* `Stop.HOLD`: after arriving, the motor **actively holds** its position (does not coast).
* Targets are **absolute angles from home**, not relative. That means errors do not pile up
  from step to step: each step re-aims at the exact angle for that position.
* `max(..., 10)` (lines 179-180): minimum speed of 10 deg/s so a tiny move is not "0 speed".
* `if abs(dx) > 0.01` (181) / `abs(dy) > 0.01` (183): an axis that does not need to move is
  **not commanded at all**.

### Worked example: line from (0,0) to (100,50) mm at 15 mm/s
* Length = sqrt(100^2 + 50^2) = 111.8 mm. Steps = int(111.8 / 3) = 37 (line 199).
* Each step: dx = 2.70 mm, dy = 1.35 mm, dist = 3.02 mm, so `t = 3.02 / 15 = 0.20 s`.
* `vx = 2.70 * 9.6 / 0.20 = 129 deg/s`, `vy = 1.35 * 4.0 / 0.20 = 27 deg/s`.
* Both finish a step after ~0.2 s -> the pen moves in direction (100,50) -> a straight line.

### Special cases
* **Horizontal line (y constant):** `dy = 0`, so only X is commanded (line 181 true, 183
  false). Y just keeps holding the position from its last `HOLD`.
* **Vertical line:** only Y moves.
* **Parallel lines / any direction:** same code. The speed *ratio* vx:vy follows the slope,
  so lines with the same slope are parallel. Nothing special-cased.

---------------------------------------------------------------------

## 6. How we decide how much to move per point  (lines 190-202, 205-221)

`line_to(x, y)` (line 190):
1. Pick speed: **15 mm/s with the pen down, 30 mm/s when travelling** (line 192-193,
   `DRAW_SPEED`, `TRAVEL_SPEED` lines 73-74).
2. **Clamp** the target into 0..150 and 0..100 mm (lines 194-195) so the machine can never
   be told to go outside its track.
3. Read where we are now: `sx, sy = pos_x, pos_y` (line 196).
4. `dist` = straight distance (198). `steps = max(1, int(dist / SEGMENT_MM))` (199), with
   `SEGMENT_MM = 3` (line 75).
5. For `i = 1..steps` (200-202): `f = i / steps` is the fraction of the way. The intermediate
   point is `start + (end - start) * f` (linear interpolation). Each one goes to `_step_to`.

**Why 3 mm segments?** Each `_step_to` aims both motors at an exact point. If we sent
one big move, the two motors would still be time-synced, but any speed mismatch or
acceleration difference would bend the line. Many short, individually synced steps keep the
path within a fraction of a mm of the true line and let us re-aim at absolute angles
every 3 mm.

`move_to(x, y)` (205): lift the pen, then `line_to` at travel speed (no drawing).

`draw_polyline(points, close)` (211):
1. `move_to(first corner)` - pen **up**, go to the first corner without drawing (requirement).
2. `pen_down()`.
3. `line_to` each next corner (217-218).
4. If `close`: `line_to(first corner)` (219-220) - this draws the last side.
5. `pen_up()`.
The polygon is therefore **one continuous stroke** (pen up only at the start and end).

---------------------------------------------------------------------

## 7. Pen / Z axis  (lines 64-70, 148-163)

* `PEN_TOUCH_ANGLE = 0`: the angle where the pen just touches paper (reference at start).
* `PEN_DOWN_ANGLE = 0 - 5 = -5` (line 68): push **5 deg below touch** so the pen presses
  the paper (and keeps marking even with a little slack).
* `PEN_UP_ANGLE = 30` (line 69): clear of the paper. Positive = lift.
* `pen_up()` / `pen_down()` use `run_target(..., Stop.HOLD, True)` (True = wait) and only
  act if the state `pen_is_down` (line 121) says a change is needed.

---------------------------------------------------------------------

## 8. Polygon input and checks  (lines 24-35, 309-326)

* **Compile-time input** (project requirement): edit the `POLYGON` list (line 28) and
  `POLYGON_UNIT_MM` (line 27) in the source before running.
* `draw_polygon` (319): converts to mm, drops a duplicated closing point if the last corner
  equals the first (322-323), checks, logs, then `draw_polyline(pts, close=True)`.
* `check_polygon` (309): warns in the log if there are fewer than 3 corners or if a corner
  is outside 150 x 100 mm. Out-of-range corners are **clamped** (line 194-195), not skipped.
* Order matters: corners are joined in list order, then the last joins back to the first.

---------------------------------------------------------------------

## 9. Likely questions and where the answer is

| Question | Answer in short | Where |
|---|---|---|
| How do you draw diagonals? | Both motors get speeds proportional to their distance, same travel time, start together, wait for both | 168-187 |
| How do you keep the motors in sync? | `wait=False` on both, then `wait_both()` | 182-185, 140-146 |
| How do you draw parallel / horizontal / vertical lines? | Same code; an axis with no movement is not commanded | 181, 183 |
| How much does each motor move per point? | target angle = mm x deg-per-mm; absolute from home | 177-178, 56-57 |
| Why break lines into 3 mm pieces? | Keeps the path straight; re-aims at absolute angles | 75, 199-202 |
| How do you convert mm to degrees? | Ruler calibration 720 deg = 75 mm (X), 300 deg = 75 mm (Y) | 50-57 |
| How do you know where (0,0) is? | Homing to touch sensors, then reset angles | 238-303 |
| How does the robot know the area is 15 x 10 cm? | `X_MAX_MM`, `Y_MAX_MM` limits + clamping | 61-62, 194-195 |
| What if the polygon is outside the area? | Warning in log, corner clamped to the border | 309-316 |
| How is the polygon given? | `POLYGON` list at compile time (cm or mm via a unit constant) | 27-35 |
| How does it start at the first corner without drawing? | `move_to` lifts the pen first | 205-216 |
| How is the shape closed? | `close=True` draws a final line to the first corner | 219-220 |
| How does the pen press on paper? | 5 deg below touch, motor holds | 66-68, 161 |
| What do the touch sensors do? | Only homing; each axis stops the instant its switch is pressed | 238-272 |
| Is it closed-loop? | Motor encoders only; no sensor on the pen itself | section 2 |
| Why are speeds different (X 150, Y 60 deg/s while homing)? | Y felt too quick / short track | 80-81 |
| What happens if homing fails? | Both motors stop, "Home failed" on screen, program exits | 226-235 |
| How can you see what it did? | `log()` prints and saves `drawing_log.txt` on the brick | 89-107 |

---------------------------------------------------------------------

## 10. Honest limitations (be ready to admit these)

* **Open loop on the machine**: encoders measure the motor, not the pen. Gear slack,
  rack skipping or a loose pen holder are invisible to the code.
* **Stop-and-go motion**: every 3 mm step ends with a `HOLD` and a wait, so the real drawing
  speed is a bit lower than 15 mm/s and the line may show tiny steps. A smoother version
  would pre-plan a speed profile across a whole line.
* **Calibration is a straight scale** (one number per axis). If the track has a slightly
  different scale along its length, we would not see it.
* **Y has little spare room**: Y_MAX is 100 mm and the track is about 104 mm.
* **Clamping hides mistakes**: an out-of-area corner is drawn on the border instead of
  stopping. The warning is only in the log.
* **Pen contact depends on the pen holder slack** (hence the 5 degree press).
