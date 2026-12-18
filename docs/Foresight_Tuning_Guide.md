# Foresight tuning – step-by-step field guide (Sankalp, Pedro v3.0.2)

Written 2026-12-07 for what is built now: **M0 Drift Check**, **M8 Validation Suite**, **LiveForesight** (Dashboard)
and the existing auto **Foresight Tuner** (Tuning OpMode). Background and reasons: `Foresight_Manual_Tuner_Plan.md`.

The idea in one line: **measure → change ONE number → measure again → keep it only if the numbers got better.**
Until the dedicated tuners (M3 braking, M4 heading, M5 translational, M6 drive) exist, M8 is the tuning loop:
it drives a test path out and back while you change `LiveForesight` values on Dashboard – they act immediately.

---

## Part 0 – Before you start (every session)

**Bring:** 3+ charged batteries (≥ 13.0 V), tape + tape measure, laptop on the robot Wi-Fi, this guide,
a log sheet (table at the end).

**Robot:** final weight (all mechanisms on), wheels and pods clean, pods touching the tiles, nothing loose.
Same tiles every session (tuning on a different floor = different numbers).

**Dashboard:** laptop on the Control Hub Wi-Fi → browser `http://192.168.43.1:8080/dash`.
- *Configuration* tab (right): groups **LiveForesight**, **ValidationSuite**, **DriftCheck**. Change a value, press Enter (or the save icon) – it is sent at once.
- *Graph* tab: add `cross_track_in`, `heading_err_deg`, `end_error_in`, `speed`, `target_velocity`, `voltage`.
- *Field* view: blue = robot, green = target, grey = start of the leg.

**Rules**
1. Battery ≥ 13.0 V to start a measurement, swap below 12.6 V. Write the voltage on every log line.
2. ONE value per change. Never two at once – you won't know which one helped.
3. Judge from at least **3 repeats** (6 legs), use the median, not the best leg.
4. Dashboard values are **lost** when the robot app restarts. Write every kept value on the log sheet straight away.
5. `LiveForesight.USE_CONSTANTS` (toggled by X in M8 INIT) **stays** until the app restarts – check the "Config" line before every run.
6. B on gamepad 1 = abort in M8. Someone stands ready to grab the robot / press STOP.

---

## Part 1 – Localization gate (M0 Drift Check) – START HERE

Foresight can only be as good as the pose. If the pose drifts, stop tuning and fix localization.

1. Driver Hub: TeleOp → **M0 Drift Check** → INIT → START.
2. **Still test (20 s):** don't touch the robot. Look at "Drift".
   - Good: < 0.05 in, < 0.1°. More = encoder noise / navX drift / a loose pod.
3. **Push checks:** tape a mark at one wheel (or frame corner) on the tiles. Press **A** (zero).
   Push the robot by hand and bring it back exactly onto the mark, same direction, press **X**.
   Do: 3× a 1-tile square, 3× a long loop (2+ tiles, some curves), 3× five full spins on the spot.
4. Read "Checks … PASS n, worst …". **Pass = every check ≤ 0.5 in and ≤ 1°.**

| What you see | Most likely cause | Fix (then redo M0) |
|---|---|---|
| Square / loop error grows with distance (e.g. 1 in after 100 in) | ticks-per-inch slightly off | **Ticks Per Inch Validation**, update `forwardTicksToInches` / `strafeTicksToInches` |
| Error mostly after spins, small after straight pushes | pod offsets wrong | **Pod Offset Validation**, update `xPodOffset` / `yPodOffset` |
| Heading error after spins > 1° | navX scale / mounting, navX not flat or loose | re-seat navX, check it reads 360° for one turn (Localization Test) |
| Random, different every time | pod not touching / slipping, loose wire, spring weak | mechanical fix |
| Still test drifts | navX drift or noisy encoder | let navX settle after power on, check wiring |

**Don't go on until M0 passes.**

---

## Part 2 – Baseline (how good is it now?)

1. M8 Validation Suite → INIT. Press **X** until "Config: Constants.foresightConfig". Repeats 3.
2. Run tests **1 Forward**, **2 Strafe**, **4 Line + turn 90**, **5 Curve** (robot anywhere, ~5 ft clear).
3. For each test write down from the summary: PASS x/y, settled median / worst (in, °), worst cross-track,
   mean leg time, voltage. Also note what you **saw**: overshoot? wobble? slow creep at the end? heading late?
4. Pull the CSV files any time: `adb pull /sdcard/FIRST/foresight`.

This is the number every change must beat.

---

## Part 3 – (Recommended) Is the auto tuner repeatable?

1. Run the auto **Foresight Tuner** (Tuning OpMode) 3 times, a fresh battery each time. Save the 3 outputs.
2. Put them side by side. Any value that differs > 10 % between runs is unreliable – that is the one to tune by hand.
3. Start values for Part 4 = the **median** of the 3 runs for each number.
   Type them into Dashboard → **LiveForesight** (same names, see the table in Part 4).
   Skip this part if the current Constants already look reasonable in Part 2.

---

## Part 4 – Tuning loop (M8 + Dashboard)

Set M8 INIT to **"Config: LiveForesight (Dashboard)"** (X). Choose the test for the step, repeats 3, START.
While it drives out and back, change ONE value on Dashboard, watch the next legs, keep or undo.
Order matters – do the steps in this order.

### The values (Dashboard → LiveForesight)

| Field | What it does | Step size |
|---|---|---|
| `HEADING_KP` | how hard it turns to fix heading error | ×1.25 / ×0.8 |
| `HEADING_KS` | small constant turn push (static friction) | +0.02 |
| `HEADING_BRAKE_LINEAR`, `HEADING_BRAKE_QUADRATIC` | predicted extra turn after braking | ×1.2 / ×0.8 |
| `FWD_BRAKE_LINEAR` + `FWD_BRAKE_QUADRATIC` | predicted stop distance forward | both ×1.1 / ×0.9 together |
| `STRAFE_BRAKE_LINEAR` + `STRAFE_BRAKE_QUADRATIC` | predicted stop distance sideways | both ×1.1 / ×0.9 together |
| `BRAKE_AGGRESSION` | < 1 = start braking earlier, > 1 = later | 0.05 |
| `FWD_TRANS_PRIMARY`, `STRAFE_TRANS_PRIMARY` | correction when ≥ `TRANS_BREAK_IN` (2.5 in) off the path | ×1.15 / ×0.85 |
| `FWD_TRANS_SECONDARY`, `STRAFE_TRANS_SECONDARY` | correction when close to the path (final accuracy) | ×1.15 / ×0.85 |
| `HOLD_TRANS_SCALING`, `HOLD_HEADING_SCALING` | how hard it holds the end pose | 0.05 |
| `COAST_KV` | drive power per in/s of target speed | ×1.05 |
| `BRAKE_KV` | power while braking | ×1.1 |
| **Don't touch** | `MAX_BRAKING_POWER` (more can overheat the hub), `NATURAL_*_DECEL` (not used by our autos), the `*_DEVIATION_TOL_*` | |

### Step 4.1 – Heading (test **4 Line + turn 90**, later test **7**)
Watch graph `heading_err_deg`, and the "settled … °" numbers.
1. If `HEADING_BRAKE_QUADRATIC` is negative (it is now: −0.000156): set it to **0** first, check nothing got worse.
2. **HEADING_KP:** turn heading reaches the target late / settled heading error > 1° → raise ×1.25.
   Keep raising until the heading **wobbles** (the graph swings + / − around 0, or the robot shakes at the end),
   then go back to ~70 % of that value. (Mentor value 1.43, auto tuner said 5.88 – the truth is in between somewhere; find it.)
3. Heading **overshoots** at the end of the turn and comes back → `HEADING_BRAKE_LINEAR` ×1.2 (brake the turn earlier).
   Heading **stops short and creeps** the last degrees → `HEADING_BRAKE_LINEAR` ×0.8.
4. A steady 0.5–2° left at the end that never closes → `HEADING_KS` 0.02, 0.04 … (stop at the first value that closes it;
   too much = the robot buzzes / twitches at rest).
**Done when:** test 4 settled heading ≤ 1° on all legs, no wobble.

### Step 4.2 – Stopping at the end, forward (test **1 Forward**)
Watch the field view and `end_error_in`; compare "arrival" vs "settled" in Last leg.
- **Overshoot** (blue passes green, then comes back; `end_error_in` dips to ~0, rises, falls again):
  1st `BRAKE_AGGRESSION` 1.0 → 0.95 → 0.9 (one step per check).
  Still overshooting at 0.85 → put aggression back to 1.0 and raise `FWD_BRAKE_LINEAR` + `FWD_BRAKE_QUADRATIC` ×1.1 together.
- **Stops short, then creeps** slowly to the end (long settle time, arrival error large, settled fine):
  `BRAKE_AGGRESSION` up 0.05, or both FWD_BRAKE values ×0.9.
- **Arrival fine but settled > 0.5 in** (stops but doesn't close the last bit) → `HOLD_TRANS_SCALING` +0.05 (to ~0.7 max);
  shakes while holding → back down.
**Done when:** test 1 all legs settled ≤ 0.5 in, settle time < ~0.5 s, no visible overshoot.

### Step 4.3 – Stopping at the end, sideways (test **2 Strafe**)
Same as 4.2 with `STRAFE_BRAKE_LINEAR` + `STRAFE_BRAKE_QUADRATIC`. Leave `BRAKE_AGGRESSION` as set in 4.2
(it applies to both); fix strafe with the STRAFE_BRAKE values only.
**Done when:** test 2 all legs pass.

### Step 4.4 – Staying on the path (tests **3 Diagonal**, **5 Curve**, then **6 FIELD**)
Watch `cross_track_in` and "worst cross-track".
- Drifts off the path, worst cross-track > 1 in (curves bulge outward) → `STRAFE_TRANS_PRIMARY` ×1.15
  (on a diagonal also `FWD_TRANS_PRIMARY`). Pedro v3 has no curve (centripetal) term – this is the only fix for curve drift.
- **Wobbles** side to side along the path → that PRIMARY ×0.85.
- Small steady offset (0.3–1 in) right before the end, or end lands to one side → `*_TRANS_SECONDARY` ×1.15.
**Done when:** worst cross-track ≤ 1 in on tests 3 and 5, and they still pass at the end.

### Step 4.5 – Speed (any line test; graph `speed` vs `target_velocity`)
- `speed` clearly below `target_velocity` while driving (not at full power) → `COAST_KV` ×1.05.
- Above → ×0.95. Usually small; skip if the tests already pass.

### Step 4.6 – Re-check
After 4.4 / 4.5 run tests 1, 2, 4 again (gains interact). If one fails, go back to its step.

---

## Part 5 – Final validation (sign-off)

1. Fresh battery (≥ 13.0 V), Config = **LiveForesight**, repeats **5**: tests 1, 2, 3, 4, 5. Every test must be **PASS 10/10**.
2. Same again with a battery at **~12.5 V** (tests 1, 2, 4). If it fails only at low voltage, note it – our drivetrain has no voltage compensation; slightly lower `BRAKE_AGGRESSION` helps.
3. On the real field: test **6** (robot on red up START) and test **7** (robot on GARDEN), 5 repeats each.
   Also **tape-measure** the real end pose after a few legs and compare with the telemetry (localizer truth check).

---

## Part 6 – Save into the code

1. Every M8 run writes `Validation_<date>_config.txt` with the live values as a ready `foresightConfig` block:
   `adb pull /sdcard/FIRST/foresight`, open the newest `_config.txt` (from a LiveForesight run).
2. Replace the `foresightConfig` block in `pedro/Constants.java` with it (keep the old one commented, with the date).
3. Also update the start values at the top of `pedro/manual/LiveForesight.java` (they don't follow Constants by themselves).
4. Build, then M8 with **Config: Constants** (X), tests 1, 2, 4, 3 repeats – must give the same result as with LiveForesight.

---

## Part 7 – Real autos (the end)

1. Run each auto 3× (red up V2, red down full / half). After each: where did it really stop at the shoot pose (tape) and
   did the turret shots land? Write it down.
2. Pose off but M8 passes → check the auto's own start-pose placement and `PathCommand` speed limits / timeouts.
3. Heading at the garden turn still late → step 4.1 with test 7.
4. Done = 3 runs in a row hit the shoot pose within 0.5 in / 1° and the shots land.

Whenever the drivetrain changes (wheels, weight, motors, pods): start again at Part 1.

---

## Quick symptom table

| Symptom | Test | Change first | Then |
|---|---|---|---|
| Pose wrong after driving around / spinning | M0 | localization (Part 1) | – |
| Passes the end point and comes back | 1 / 2 | `BRAKE_AGGRESSION` ↓ | `*_BRAKE_LINEAR/QUADRATIC` ↑ |
| Stops early, creeps to the end | 1 / 2 | `BRAKE_AGGRESSION` ↑ | `*_BRAKE_*` ↓ |
| Stopped, but 0.5–1 in off and stays | 1 / 2 | `HOLD_TRANS_SCALING` ↑ | `*_TRANS_SECONDARY` ↑ |
| Heading late / not reached | 4 / 7 | `HEADING_KP` ↑ | `HEADING_KS` |
| Heading overshoots then returns | 4 / 7 | `HEADING_BRAKE_LINEAR` ↑ | `HEADING_KP` ↓ |
| Heading shakes / buzzes at rest | 4 | `HEADING_KP` ↓ | `HEADING_KS` ↓ |
| Curves bulge outward | 5 / 6 | `STRAFE_TRANS_PRIMARY` ↑ | `FWD_TRANS_PRIMARY` ↑ |
| Wobbles along the path | 3 / 5 | `*_TRANS_PRIMARY` ↓ | – |
| Fine on a full battery, bad on a low one | any | charge more often | `BRAKE_AGGRESSION` ↓ a little |

## Log sheet (copy per session)

| # | Time | Battery V | Test | Value changed (old → new) | PASS | Settled median in / ° | Worst cross in | Seen | Keep? |
|---|---|---|---|---|---|---|---|---|---|
| 1 | | | | baseline (Constants) | | | | | |
| 2 | | | | | | | | | |
