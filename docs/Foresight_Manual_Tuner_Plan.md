# Foresight Manual Tuner – analysis, plan and procedure (Pedro v3.0.2)

Written 2026-12-07. Sources checked:
Pedro core 3.0.2 (`Foresight`, `ForesightConfig`, `ForesightPowerAllocator`, `Controller`, `Utils`), revhub 3.0.2 (`Mecanum`),
our `pedro/procedures/ForesightTuner.java`, `Tests.java` and `Constants.java`, and Quickstart **v2.1.2** `Tuning.java` (manual tuners).

---

## 1. How Foresight uses each number (what we are actually tuning)

| Config value | Where it is used | Effect if wrong |
|---|---|---|
| `linearBrakeCoefficients`, `quadraticBrakeCoefficients` (fwd, strafe) | `getBrakeDisplacement`: predicted stop distance `d = L·v + Q·v·|v|`. The **projected pose** (pose + predicted stop) is what every correction is computed on. Also `getVelocityToBrakeInTime` (when braking starts). | Too small → brakes late, **overshoots the end**, oscillates back. Too big → brakes early, slow creep, stops short. Also distorts translational and heading error during the whole path. |
| `headingBrakeCoefficients` (x = linear, y = quadratic) | Predicted heading still to turn after braking. | Heading overshoot / wobble at the end of a turn (the garden-turn problem). **Ours: y = −1.56e-4 is negative** – a non-physical fit. |
| `headingFeedback` (kP) | Heading correction on the projected heading. | Low → slow turn, heading lag. High → oscillation. Ours: mentor 1.43 vs auto-tune 5.88 – 4× apart. |
| `headingStaticFF` (kS, default 0) | Constant push in the turn direction. | Needed if small heading errors never close (static friction). |
| `forwardTranslational`, `strafeTranslational` (piecewise P: secondary below 2.5 in, primary at 2.5 in and above) | Correction toward the path, on the projected pose. **Also the only thing correcting curve drift**: v3 sends a zero normal (centripetal) feed-forward. | Low → drifts off curves, end-pose error. High → side-to-side wobble. |
| `coast` kV | Drive power while not braking = kV × target velocity (no velocity feedback). | Speed lower or higher than planned. |
| `brake` kV | Drive power while braking = kV × velocity-to-brake-in-time. | Brake profile tracking. |
| `maxAchievableForward/StrafeVelocity` | Path target-speed cap, `targetVel ≥ max` → full power. | Too low → robot thinks it is at max early. |
| `naturalForward/StrafeDeceleration` | **Only** when `maxDecelerationConstraint` / `maxDecelerationScale` is set (default NONE). | Not used by our autos now – low priority. |
| `maxBrakingPower` (0.2), `brakeAggression` (1.0), `holdPoint*Scaling` (0.45 / 0.35), `translational/headingDeviationTolerance`, end constraints (`translationalConstraint` 0.1 in, `headingConstraint` 0.007 rad, `velocityConstraint` 0.1, `timeoutConstraint` 100 ms, `parametricTConstraint` 0.025) | Defaults; the auto tuner never touches them. | `brakeAggression` < 1 is the quick fix for overshoot; hold scalings decide how hard the end pose is held. |

Useful for a manual tuner: `Controller.proportional(Supplier)` / `proportionalFeedforward(Supplier)` exist, and every
`ConfigVar.set()` is public, so **Dashboard values can be changed live while the robot follows paths**
(exception: natural deceleration is copied in the `Foresight` constructor).

---

## 2. Why the current auto-tune gives inconsistent / inaccurate paths

Found in our code + the library (ranked by likely impact):

1. **No battery-voltage compensation anywhere.** revhub `Mecanum` sends raw power (only Swerve reads a voltage sensor).
   Max velocity, braking distance, sys-ID gains all change with battery voltage → every run of the tuner measures a different robot.
2. **Forward braking is fitted only up to 0.7 power, 5 trials** (`ForwardBraking.maxPower = 0.7`, `trials = 5`).
   Paths run up to 80 in/s, so the quadratic is **extrapolated** beyond the measured speeds. v2's PredictiveBrakingTuner used
   12 trials from power 1.0 down to 0.2.
3. **Braking is measured differently from how Foresight brakes.** Tuner: ~0 power (`brakingPower = 0.001`, motor brake mode).
   Follower: `brake` kV × target velocity, reverse power clamped to `maxBrakingPower` 0.2. v2 measured with −0.2 (= max braking power).
   The predicted stop distance therefore doesn't match what really happens at the end of a path.
4. **Heading braking end test `|ω| > 0.001 rad/s`** – about the navX noise level, so trials can run to `MAX_BRAKE_TIME` (3 s) and add
   drift to the "braking angle". The result here was a negative quadratic coefficient.
5. **Gains from one 1.2 s step at 0.4 power** (Heading / Translational sys-ID): K = average of the last 15 samples (robot may still be
   accelerating), tau from a log fit, then kP = tau·α²/K with **fixed α** (18.25 heading, 10.2 / 6.2 translational).
   One noisy trial → the gain; α (the aggressiveness) cannot be changed.
6. **Max velocity = average of the last 10 loop samples** before 48 in; deceleration = average of finite-difference accelerations
   (very noisy). One trial each, one direction.
7. **No validation step.** The tuner never runs a path and checks the end error, so nothing tells you the numbers are good.
8. **Pose drift is a localizer problem first.** Constants notes the pod-offset validation still "wanders 1.8–3.3 in". If the
   localizer drifts, the tuner measures drift as braking / velocity, and no Foresight gain can fix the path.

---

## 3. What v2.1.2 had (manual, live-tuned) vs v3 (one-shot auto)

| v2.1.2 Tuning (Panels, live PIDF) | v3 equivalent | In the manual tuner |
|---|---|---|
| Forward / Lateral / Turn tuner (push by hand, ticks→in) | Two Wheel Tuner + our TicksPerInch / PodOffset validation | Keep ours (gate 0) |
| Forward / Lateral Velocity tuner | Max Forward / Strafe Velocity | M1 – multi-trial, both directions, voltage logged |
| Forward / Lateral Zero-Power Acceleration | Natural Deceleration | M2 – regression fit (low priority) |
| PredictiveBrakingTuner (12 trials, −0.2 brake) | Forward / Strafe / Heading Braking | M3 – full speed range, choose brake mode, show fit + residuals |
| TranslationalTuner (push robot, live PIDF, error graph) | (sys-ID only) | M5 – hold + push, live primary / secondary kP |
| HeadingTuner (twist robot, live PIDF) | (sys-ID only) | M4 – hold + twist, live kP / kS |
| DriveTuner / Line (back-and-forth, live) | Tests → Line (no numbers shown) | M6 – line with velocity and end-error graphs |
| CentripetalTuner / Triangle / Circle | Tests → Curve | M7 – curve, normal-error graph |
| — | — | M8 – repeatable validation suite with pass criteria |

---

## 4. Manual tuner – design

**Not a replacement for the auto tuner:** auto-tune gives the starting numbers; the manual tuner checks and fine-tunes them.
Separate package `pedro/manual/`, normal `LinearOpMode`s (group "Foresight Manual"), FTC Dashboard (slothboard, already in
the project) for live values, graphs and the field drawing. The auto `ForesightTuner` and `Constants` stay as they are.

### 4.1 Shared pieces
- **`LiveForesight`** (`@Config`): one static field per config value, starting from `Constants.foresightConfig`.
  Builds a `ForesightConfig` whose controllers use **suppliers** (`Controller.proportional(() -> HEADING_KP)`), and
  `apply()` re-`set()`s the matrices / vectors / scalars every loop → Dashboard edits act immediately.
  `printConstants()` writes a paste-ready `foresightConfig` block (same format as the auto tuner) to telemetry + log.
- **`RunLogger`**: per loop: time, battery voltage, pose, velocity, target pose, translational / heading error,
  target velocity, isBraking, drive powers → CSV in `/sdcard/FIRST/foresight/<opmode>_<n>.csv` and Dashboard graphs.
- **Gate checks** before driving: battery ≥ 12.8 V (warn) / ≥ 12.5 V (refuse), localizer reports a pose.
- **Gamepad standard** (all OpModes): A = start / next trial, B = stop, X = accept result into `LiveForesight`,
  Y = repeat last trial, dpad = choose parameter / step, bumpers = ± step. Everything also editable on Dashboard.

### 4.2 OpModes
| # | OpMode | What it does | Output / acceptance |
|---|---|---|---|
| M0 | **Drift Check** | Hold pose 0 for 20 s, then you push the robot round a 1-tile square and back to the start mark; then 5 full turns by hand. | Pose error at the mark. **Must be < 0.5 in and < 1° before any Foresight tuning**, else fix pods / offsets / navX first. |
| M1 | **Max Velocity** | Full power fwd + back (and left + right), N trials, distance input (default 72 in). Steady-state = median of the plateau, not the last 10 samples. | Mean ± spread, voltage-normalised value. Accept if spread < 3 %. |
| M2 | **Natural Decel** | Coast-down from v, fit a line to v(t) (regression), N trials. | Only needed if decel constraints are used. |
| M3 | **Braking** (fwd / strafe / heading) | Trials over power 1.0 → 0.2 (12, both directions). Brake mode selectable: *zero power* or *−maxBrakingPower*. Shows each (v, d), the fit L, Q, R², residuals; refuses negative coefficients. Then **check mode**: drive at a chosen speed, brake, show predicted vs real stop distance. | Coefficients with R² > 0.98 and check error < 1 in (< 3° heading). |
| M4 | **Heading Hold** | `hold()` at pose 0; you twist the robot; graph heading error. Live: heading kP, kS, holdPointHeadingScaling. Optional "auto step": commanded ±90° turns, shows overshoot % and settle time. | No oscillation, overshoot < 2°, settle < 0.6 s for 90°. |
| M5 | **Translational** | Hold + push forward and sideways; then a 48 in line with a lateral push mid-path. Live primary / secondary kP and the 2.5 in breakpoint. | Returns to the line without wobble; cross-track error < 0.5 in at speed. |
| M6 | **Drive / Brake** | 48–72 in line back and forth (like v2 DriveTuner). Graph target vs real tangential velocity, end overshoot. Live coast kV, brake kV, brakeAggression, maxBrakingPower, brake-coefficient scale. | End error < 0.5 in, no reverse "bounce", ≤ 1 overshoot. |
| M7 | **Curve** | Curve and S-curve (and our real garden / flower curves). Graph normal error vs curvature. | Max cross-track < 1 in, end error < 0.5 in. |
| M8 | **Validation Suite** | Fixed set: fwd 48, strafe 48, diagonal, 90° turn-while-moving, curve, plus the real auto paths (preload→garden, garden→shoot with the turn). 5 repeats each, logs end error x / y / heading, max deviation, time. | Table + pass / fail. The **only** sign-off for new constants. |

---

## 5. Process to follow (do it in this order, every time the drivetrain changes)

**Rules for every session**
- Same field tiles, clean wheels, final robot weight (all mechanisms on), battery **charged and ≥ 13.0 V at start**; swap at 12.6 V.
- One parameter at a time. Record every change in a log (date, value before / after, voltage, result).
- Repeat each test at least 3×; trust the median, not one run.
- Dashboard values are lost on restart → copy accepted values into `Constants` the same day.

**Step 0 – Localization gate (M0 + existing validation OpModes).** If drift > 0.5 in / 1°, stop and fix:
pod offsets (PodOffsetValidation), ticks-per-inch, pod spring pressure, navX mounting / calibration. Nothing below is valid until this passes.

**Step 1 – Repeatability of the auto tuner.** Run the auto `ForesightTuner` 3× (fresh battery each time); put the 3 outputs side by side.
Any value with > 10 % spread is the one to tune manually first. Keep the median set as the starting point.

**Step 2 – Max velocity (M1)**, then **Step 3 – braking forward / strafe / heading (M3)** with the check mode.

**Step 4 – Heading (M4)**: kP first (raise until it starts to oscillate, then back off ~30 %), kS only if small errors never close,
then heading brake check.

**Step 5 – Translational (M5)**: primary kP (errors ≥ 2.5 in) for recovery, secondary kP for the final hold; no wobble.

**Step 6 – Drive (M6)**: coast kV (velocity follows the target), brake kV, then `brakeAggression` (lower for less overshoot)
before touching the brake coefficients again.

**Step 7 – Curves (M7).** If curves drift, raise translational kP (no centripetal term in v3).

**Step 8 – Validation (M8)** at 13.0 V and again at 12.5 V. Pass → copy into `Constants`, note the date. Fail → go back to the step
for the failing number (overshoot → 3 / 6, curve drift → 5 / 7, heading → 4).

**Step 9 – Real autos.** Run each auto 3×, measure the robot's real end pose at the shoot pose against the field (tape).

---

## 6. Build order (once this plan is approved)

1. `LiveForesight` + `RunLogger` + M0 Drift Check + M8 Validation Suite (measure before tuning).
2. M3 Braking + M6 Drive (the most likely cause of end overshoot).
3. M4 Heading + M5 Translational.
4. M1, M7, M2.

Each OpMode compiles on its own and is listed in the Driver Hub group "Foresight Manual". Nothing in the autos changes.

**Status 2026-12-07 – set 1 built (compiles, not yet run on the robot):** `pedro/manual/`
`LiveForesight` (Dashboard config + paste-ready block), `RunLogger` (CSV in `/sdcard/FIRST/foresight/`, Dashboard graphs + field),
`DriftCheck` ("M0 Drift Check"), `ValidationSuite` ("M8 Validation Suite", tests 1–5 anywhere, 6–7 on the real field).

## 7. Decisions (2026-12-07)
- Live tuning: **FTC Dashboard (slothboard) only** – no Panels.
- Auto `ForesightTuner`: **left as it is**; the manual M3 braking test replaces its braking / heading-braking numbers.
- Validation pass limits: **end error ≤ 0.5 in and ≤ 1°**.
