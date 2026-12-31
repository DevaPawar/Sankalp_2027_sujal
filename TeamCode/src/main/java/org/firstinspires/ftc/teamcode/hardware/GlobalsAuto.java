package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

/*
 * AUTONOMOUS-only numbers (Red / Blue autos), FTC Dashboard: "GlobalsAuto".
 * The autos also use GlobalsTeleOp: shooter hub PIDF (SHOOTER_V1_k*), SHOOTER_READY_TOL, intake / shot beam rules
 * (ALL_BROKEN_S, FEED_DELAY_S, CLEAR_S, SHOT_MAX_S, SLOW feed powers), HOOD_POS, SERVO2_*, FLAP_*.
 * Turret / shooter values: find them in TEST MODE (gamepad2 Y) of TeleOp 4 (pose buttons for the shoot poses) or TeleOp 1.
 * Dashboard changes are LOST on restart - type good values in here.
 */
@Config
public class GlobalsAuto {

    // ==================== RED UP 2 TIP PARK (sankalp_red_up_2_tip_park) ====================
    // SHOOT POSE 1 = START (28.75, 8.75, 270): preloads -> red UP hive (3 pollen), 49.6 in
    public static double RED_UP_TURRET_SHOOT1 = 0.34; //0.375;  // 144.2 deg, measured 2026-12-04 (matches the computed aim)
    public static double RED_UP_SHOOTER_VEL_SHOOT_POSE_1 = 2000;   // ticks/s
    // SHOOT POSE 2 = SHOOT (28.75, 132.75, 90): garden + flower pollen -> red DOWN hive (nearest), 52.4 in (turret pivot)
    public static double RED_UP_TURRET_SHOOT2 = 0.66;  // 213.6 deg, COMPUTED - check in TeleOp 4 test mode
    public static double RED_UP_SHOOTER_VEL_SHOOT_POSE_2 = 2000;   // ticks/s
    // (the shooter speeds are for this auto only; TeleOp keeps SHOOTER_V1_VELOCITY)

    // ==================== RED UP 2 TIP PARK SUJAL (sankalp_red_up_2_tip_park_sujal) ====================
    // SHOOT POSE 1 = START (40.75, 8.75, 270): preloads -> red UP hive, 43.7 in (turret pivot)
    // Measure in TeleOp 4 TEST MODE with the robot on this START, WITHOUT the shoot pose buttons
    // (those reset to the OLD start and change RED_UP_TURRET_SHOOT1), then type the numbers in here.
    public static double RED_UP_SUJAL_TURRET_SHOOT1 = 0.398;   // 157.1 deg, COMPUTED - not measured yet
    public static double RED_UP_SUJAL_SHOOTER_VEL_SHOOT_POSE_1 = 1980;   // ticks/s, START VALUE (old pose 1, 49.6 in) - tune
    // SHOOT POSE 2 = SHOOT (28.75, 132.75, 90), the same pose as the red up auto above: uses RED_UP_TURRET_SHOOT2 + RED_UP_SHOOTER_VEL_SHOOT_POSE_2

    // ==================== RED UP 2 TIP PARK V3, no flower (sankalp_red_up_2_tip_park_v3) ====================
    // SHOOT POSE 1 = START (40.75, 8.75, 270): preloads -> red UP hive, 43.7 in (same start as SUJAL above)
    public static double RED_UP_V3_TURRET_SHOOT1 = 0.42;   // 162.0 deg (set on the field; computed was 0.398 = 157.1 deg)
    public static double RED_UP_V3_SHOOTER_VEL_SHOOT_POSE_1 = 2000;   // ticks/s, START VALUE (= RED_UP pose 1, 2000) - tune
    // SHOOT POSE 2 = SHOOT (28, 127, 90) since "disabled added": garden pollen -> red DOWN hive, 48.2 in (turret pivot)
    // 0.661 was COMPUTED for the OLD pose (29.07, 128.28) = 216.2 deg. For (28, 127) the same formula gives 0.670 (218.2 deg).
    public static double RED_UP_V3_TURRET_SHOOT2 = 0.661;   // CHECK on the field: 0.670 if it shoots to the side
    public static double RED_UP_V3_SHOOTER_VEL_SHOOT_POSE_2 = 1950;   // ticks/s, START VALUE (= RED_UP pose 2, 52.4 in, 2000) - tune
    // Measure both in TeleOp 4 TEST MODE with the robot on each pose, WITHOUT the shoot pose buttons
    // (those reset to the V2 poses and change the RED_UP_* numbers), then type the numbers in here.

    // ==================== RED UP 2 TIP FLOWER PARK V4 LOG (sankalp_red_up_2_tip_flower_park_v4) ====================
    // = V3 + flower pickup, SHOT 3 FROM THE FLOWER POSE (no driving back to SHOOT), park from the flower.
    public static double RED_UP_V4_TURRET_SHOOT1 = 0.42;          // START (40.75, 8.75, 270) -> red UP hive (= V3)
    public static double RED_UP_V4_SHOOTER_VEL_SHOOT_POSE_1 = 2000;
    public static double RED_UP_V4_TURRET_SHOOT2 = 0.661;         // V4 SHOOT (27, 127, 90) -> red DOWN hive (kept as set on the field)
    public static double RED_UP_V4_SHOOTER_VEL_SHOOT_POSE_2 = 1950;
    // SHOT 3 at the flower, where the robot really stops (~46.3-47.1, 125.4-126.0; FLOWER is y 127.75 but the flower blocks it)
    // -> red DOWN hive (nearest), ~38.4 in. COMPUTED for (46.25, 125.75, 90). The robot often stands 3-4 deg twisted there
    // (logs) = ~0.014 more. If it shoots to one side: right of the hive -> lower, left -> higher.
    public static double RED_UP_V4_TURRET_FLOWER = 0.578;
    public static double RED_UP_V4_HOOD_FLOWER = 0.60;            // shot 3 hood (shots 1 + 2 + TeleOp: GlobalsTeleOp.HOOD_POS 0.55).
                                                                  // Set when leaving for the flower, back to HOOD_POS at park.
                                                                  // CHECK THE DIRECTION: if the hood went DOWN, use 0.50 instead.
    public static double RED_UP_V4_SHOOTER_VEL_FLOWER = 1900;     // ticks/s, START VALUE (closer than shot 1 / 2: 38 in) - tune
    public static double RED_UP_V4_TO_FLOWER_TIMEOUT_S = 2.5;     // shoot -> flower path is cut off after this (it gets close in ~1.6 s;
                                                                  // was AUTO_PATH_TIMEOUT_S 4 s and it ALWAYS ran into it, pushing)
    public static double RED_UP_V4_FLOWER_INTAKE_S = 3.0;         // flower: after ARRIVING intake until all 4 beams, at most this long
                                                                  // (logs: no new pollen came in later than ~2.5 s after arriving)
    public static double RED_UP_V4_SERVO2_UP_PARK_AT = 0.4;    // flower deploy stays DOWN through the flower shot, goes UP when
                                                                  // the park path is this far done (0.4 = ~5 in back + ~6 in left of the flower)
    public static double RED_UP_V4_FLOWER_LATEST_S = 18.5;        // go to the flower only if shot 2 is done before this (s after START),
                                                                  // else straight to park
    // FLOWER NUDGE (after the to-flower path, intake running): back straight down off the flower this far, then in again
    // (pushes the flower pollen into the intake). Stops at once when all 4 beams are broken. Max time = WAIT + 2*STEP*TIMES.
    public static int RED_UP_V4_FLOWER_NUDGE_TIMES = 2;           // out + in this many times (0 = no flower nudge)
    public static double RED_UP_V4_FLOWER_NUDGE_BACK_IN = 2.5;    // ... how far it backs out (in). Keep it small: 2-4
    public static double RED_UP_V4_FLOWER_NUDGE_WAIT_S = 0.5;     // ... wait this long after arriving first (pollen often goes in by itself)
    public static double RED_UP_V4_FLOWER_NUDGE_STEP_MAX_S = 0.5; // ... each move (out / in) at most this long
    public static double RED_UP_V4_PRELOAD_DELAY_S = 0.5;         // preload shot: after the flywheel is at speed, wait this long, then shoot
    public static double RED_UP_V4_PRELOAD_READY_TOL = 30;  // PRELOAD shot only: flywheel "at speed" within this (ticks/s)
    public static double RED_UP_V4_PRELOAD_SPINUP_S = 1.5;   // PRELOAD only: wait up to this long for that speed (flywheel starts
                                                                  // from 0, needs ~1.0-1.15 s; AUTO_SPINUP_TIMEOUT_S 0.5 gave up too early)
    public static double RED_UP_V4_SHOT2_READY_TOL = 40;          // shot 2 only: flywheel counts as "at speed" within this (ticks/s).
                                                                  // It holds ~30-40 above target (1950 -> 1980), so 15 never passed and
                                                                  // it always waited the full 2 s. Other shots + TeleOp: SHOOTER_READY_TOL
    public static double RED_UP_V4_SHOT_WAIT_S = 0.5;             // before shot 2: robot stopped, wait this long, then shoot
    public static double RED_UP_V4_FLOWER_SHOT_WAIT_S = 1.0;      // before shot 3 (flower): after the intake + straightening + deploy UP,
                                                                  // wait this long, then shoot (the shot itself feeds SLOW until the beams
                                                                  // are clear + CLEAR_S + AUTO_SHOOT_EXTRA_S 2 s: late pollen go out too)
    public static double RED_UP_V4_FLOWER_SHOT_READY_TOL = 40;    // shot 3 (flower) only: flywheel counts as "at speed" within this
                                                                  // (ticks/s), same as RED_DOWN_V2_SHOT_READY_TOL

    // RED UP V5 (sujal/sankalp_red_up_2_tip_flower_park_autoV5_log) = V4 LOG exactly (it uses ALL the RED_UP_V4_* values above)
    // + flywheel BATTERY COMPENSATION. The hub speed control does not know the battery: full battery -> flywheel settles
    // above target, low battery -> below (logs: ~40 ticks/s per volt). V5 works out kF ONCE at START and keeps it fixed
    // for the whole auto (no changes while running = no speed kicks):
    //     kF = SHOOTER_V1_kF x RED_UP_V5_COMP_REF_V / INIT battery   (INIT battery = average of the last 1 s of INIT,
    //     nothing running = the resting voltage the Driver Station shows; never more than +-RED_UP_V5_COMP_MAX)
    public static boolean RED_UP_V5_BATT_COMP = true;    // false = V5 behaves exactly like V4 (for an A/B test)
    public static double RED_UP_V5_COMP_REF_V = 13.3;    // INIT battery where kF is NOT changed (V4 logs: 13.3 V at INIT
                                                         // -> flywheel ~+18 before the shots, scored well).
                                                         // Every shot too SHORT -> raise it 0.2; too LONG -> lower it 0.2
    public static double RED_UP_V5_COMP_MAX = 0.10;      // kF never moves more than this (0.10 = +-10 %) from SHOOTER_V1_kF

    // BLUE UP V4 (sujal/sankalp_blue_up_2_tip_flower_park_autoV4_log) = copy of the RED_UP_V4_* values (field turned 180 deg:
    // same distances + angles to the hive -> same turret / shooter / hood / times). Fine-tune blue here.
    public static double BLUE_UP_V4_TURRET_SHOOT1 = 0.42;
    public static double BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_1 = 1920;
    public static double BLUE_UP_V4_TURRET_SHOOT2 = 0.661;
    public static double BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_2 = 1920;
    public static double BLUE_UP_V4_TURRET_FLOWER = 0.578;
    public static double BLUE_UP_V4_HOOD_FLOWER = 0.62;
    public static double BLUE_UP_V4_SHOOTER_VEL_FLOWER = 1850;
    public static double BLUE_UP_V4_TO_FLOWER_TIMEOUT_S = 2.5;
    public static double BLUE_UP_V4_FLOWER_INTAKE_S = 3.0;
    public static double BLUE_UP_V4_SERVO2_UP_PARK_AT = 0.4;    // flower deploy stays DOWN through the flower shot, goes UP when
                                                                  // the park path is this far done (0.4 = ~5 in back + ~6 in left of the flower)
    public static double BLUE_UP_V4_FLOWER_LATEST_S = 18.5;
    public static int BLUE_UP_V4_FLOWER_NUDGE_TIMES = 2;
    public static double BLUE_UP_V4_FLOWER_NUDGE_BACK_IN = 2.5;
    public static double BLUE_UP_V4_FLOWER_NUDGE_WAIT_S = 0.5;
    public static double BLUE_UP_V4_FLOWER_NUDGE_STEP_MAX_S = 0.5;
    public static double BLUE_UP_V4_PRELOAD_DELAY_S = 0.5;
    public static double BLUE_UP_V4_PRELOAD_READY_TOL = 15; // PRELOAD shot only: flywheel "at speed" within this (ticks/s)
    public static double BLUE_UP_V4_PRELOAD_SPINUP_S = 1.5;  // PRELOAD only: wait up to this long for that speed (flywheel starts
                                                                  // from 0, needs ~1.0-1.15 s; AUTO_SPINUP_TIMEOUT_S 0.5 gave up too early)
    public static double BLUE_UP_V4_SHOT2_READY_TOL = 40;
    public static double BLUE_UP_V4_SHOT_WAIT_S = 0.5;
    public static double BLUE_UP_V4_FLOWER_SHOT_WAIT_S = 1.0;
    public static double BLUE_UP_V4_FLOWER_SHOT_READY_TOL = 40;   // shot 3 (flower) only: "at speed" within this (ticks/s), as red V4

    // BLUE UP V5 (sujal/sankalp_blue_up_2_tip_flower_park_autoV5_log) = Blue V4 LOG exactly (it uses ALL the BLUE_UP_V4_*
    // values above) + flywheel BATTERY COMPENSATION, same as RED_UP_V5_*: kF worked out ONCE at START, fixed for the auto:
    //     kF = SHOOTER_V1_kF x BLUE_UP_V5_COMP_REF_V / INIT battery   (average of the last 1 s of INIT, never more than +-MAX)
    public static boolean BLUE_UP_V5_BATT_COMP = true;   // false = Blue V5 behaves exactly like Blue V4
    public static double BLUE_UP_V5_COMP_REF_V = 13.3;   // INIT battery where kF is NOT changed (same as red).
                                                         // Every shot too SHORT -> raise it 0.2; too LONG -> lower it 0.2
    public static double BLUE_UP_V5_COMP_MAX = 0.10;     // kF never moves more than this (0.10 = +-10 %) from SHOOTER_V1_kF

    // ==================== RED DOWN (full tip flower intake + park, half tip park) ====================
    // Start = shoot pose (28.75, 132.75, 90) = red up SHOOT POSE 2 -> shots use RED_UP_TURRET_SHOOT2 + RED_UP_SHOOTER_VEL_SHOOT_POSE_2
    // RED DOWN HALF TIP PARK V2 LOG (sujal/sankalp_red_down_half_tip_park_autoV2_log): preload shot at START, then the
    // red up V4 flower (intake + nudge + flower shot from the flower), park. Preload numbers = the half tip park ones
    // (RED_UP_TURRET_SHOOT2 / RED_UP_SHOOTER_VEL_SHOOT_POSE_2 / RED_DOWN_START_DELAY_S), flower numbers = RED_UP_V4_* copies
    // (same flower spot). Own variables, so tuning this auto never changes V4 or the old half tip park.
    public static double RED_DOWN_V2_START_DELAY_S = 5;           // wait after START before the preload shot (0 = none)
    public static double RED_DOWN_V2_TURRET_PRELOAD = 0.66;       // START (28.75, 132.75, 90) -> red DOWN hive
    public static double RED_DOWN_V2_SHOOTER_VEL_PRELOAD = 2000;  // ticks/s
    public static double RED_DOWN_V2_TURRET_FLOWER = 0.578;       // FLOWER (46, 126, 90) -> red DOWN hive (= RED_UP_V4_TURRET_FLOWER)
    public static double RED_DOWN_V2_HOOD_FLOWER = 0.60;          // flower shot hood (preload: GlobalsTeleOp.HOOD_POS), back at park
    public static double RED_DOWN_V2_SHOOTER_VEL_FLOWER = 1900;   // ticks/s (= RED_UP_V4_SHOOTER_VEL_FLOWER)
    public static double RED_DOWN_V2_FLOWER_INTAKE_S = 3.0;       // after ARRIVING at the flower: intake until 1111, at most this long
    public static int RED_DOWN_V2_FLOWER_NUDGE_TIMES = 2;         // flower nudge: out + in this many times (0 = none)
    public static double RED_DOWN_V2_FLOWER_NUDGE_BACK_IN = 2.5;  // ... how far it backs out (in)
    public static double RED_DOWN_V2_FLOWER_NUDGE_WAIT_S = 0.5;   // ... wait after arriving first
    public static double RED_DOWN_V2_FLOWER_NUDGE_STEP_MAX_S = 0.9; // ... each move at most this long
    public static double RED_DOWN_V2_SERVO2_UP_PARK_AT = 0.4;    // flower deploy stays DOWN through the flower shot, goes UP when
                                                                  // the park path is this far done (0.4 = ~5 in back + ~6 in left of the flower)
    public static double RED_DOWN_V2_FLOWER_SHOT_WAIT_S = 1.0;    // then wait this long, then shoot
    public static double RED_DOWN_V2_PRELOAD_READY_TOL = 30; // PRELOAD shot only: flywheel "at speed" within this (ticks/s)
    public static double RED_DOWN_V2_PRELOAD_SPINUP_S = 1.5; // PRELOAD only: wait up to this long for that speed (flywheel starts
                                                                  // from 0, needs ~1.0-1.15 s; AUTO_SPINUP_TIMEOUT_S 0.5 gave up too early)
    public static double RED_DOWN_V2_SHOT_READY_TOL = 40;         // flower shot only: flywheel counts as "at speed" within this
                                                                  // (ticks/s; it holds ~30-40 above target, SHOOTER_READY_TOL 15 never passes)
    public static double RED_DOWN_V2_FLOWER_LATEST_S = 18.5;      // go to the flower only if the preload shot is done before this
                                                                  // (s after START), else straight to park

    // ==================== BLUE DOWN HALF TIP PARK V2 CAM LOG (sujal/sankalp_blue_down_half_tip_park_autoV2_cam_log) ====================
    // = Red Down Half Tip Park V2 CAM LOG turned 180 deg (bluepaths/sankalp_blue_down_half_tip_park_v2). Copies of RED_DOWN_V2_*
    // (same turret / speed / hood numbers: everything mirrored). Own variables -> tune blue without touching red.
    // Tip camera: GlobalsAuto TIP_CAM_* (shared), blue cell tags TIP_CAM_BLUE_FIRST_TAG.
    public static double BLUE_DOWN_V2_START_DELAY_S = 5;
    public static double BLUE_DOWN_V2_TURRET_PRELOAD = 0.66;
    public static double BLUE_DOWN_V2_SHOOTER_VEL_PRELOAD = 1950;
    public static double BLUE_DOWN_V2_TURRET_FLOWER = 0.578;
    public static double BLUE_DOWN_V2_HOOD_FLOWER = 0.60;
    public static double BLUE_DOWN_V2_SHOOTER_VEL_FLOWER = 1900;
    public static double BLUE_DOWN_V2_FLOWER_INTAKE_S = 3.0;
    public static int BLUE_DOWN_V2_FLOWER_NUDGE_TIMES = 2;
    public static double BLUE_DOWN_V2_FLOWER_NUDGE_BACK_IN = 2.5;
    public static double BLUE_DOWN_V2_FLOWER_NUDGE_WAIT_S = 0.5;
    public static double BLUE_DOWN_V2_FLOWER_NUDGE_STEP_MAX_S = 0.9;
    public static double BLUE_DOWN_V2_SERVO2_UP_PARK_AT = 0.4;
    public static double BLUE_DOWN_V2_FLOWER_SHOT_WAIT_S = 1.0;
    public static double BLUE_DOWN_V2_PRELOAD_READY_TOL = 30; // PRELOAD shot only: flywheel "at speed" within this (ticks/s)
    public static double BLUE_DOWN_V2_PRELOAD_SPINUP_S = 1.5; // PRELOAD only: wait up to this long for that speed (flywheel starts
                                                                  // from 0, needs ~1.0-1.15 s; AUTO_SPINUP_TIMEOUT_S 0.5 gave up too early)
    public static double BLUE_DOWN_V2_SHOT_READY_TOL = 40;
    public static double BLUE_DOWN_V2_FLOWER_LATEST_S = 18.5;

    // ==================== TIP CAM (vision/TipDetector, "Red Down Half Tip Park V2 CAM LOG", "Tip Cam Tune") ====================
    // The webcam watches our hive CELL's 4 AprilTags. At INIT (cell LOWERED) it learns how high each tag is (baseline).
    // After START it says TIPPED when the tags are TIP_CAM_RISE_IN higher than that baseline, for TIP_CAM_CONFIRM_FRAMES
    // camera frames in a row AND TIP_CAM_CONFIRM_S. Relative to its own baseline -> camera height / angle / lens need not be exact.
    // Tune everything with the "Tip Cam Tune" OpMode (Test group), then WRITE the values here (Dashboard changes are lost).
    public static String TIP_CAM_NAME = "Webcam 1";        // robot configuration name of the webcam
    public static int TIP_CAM_RED_FIRST_TAG = 30;          // red target CELL = tags 30, 31, 32, 33 (check in Tip Cam Tune)
    public static int TIP_CAM_BLUE_FIRST_TAG = 38;         // blue target CELL = tags 38..41 (for a blue CAM auto later)
    public static double TIP_CAM_TAG_SIZE_IN = 3.25;       // black square edge of one tag (BIOBUZZ: 3.25 in)
    public static double TIP_CAM_RISE_IN = 8.0;            // TIPPED = tags this much higher than at INIT (a tip lifts ~20 in)
    public static int TIP_CAM_CONFIRM_FRAMES = 5;          // ... in this many camera frames in a row
    public static double TIP_CAM_CONFIRM_S = 0.25;         // ... and for at least this long (no single-frame mistakes)
    public static double TIP_CAM_AFTER_TIP_WAIT_S = 0.3;   // tip seen -> wait this long (cell settles), then shoot
    public static double TIP_CAM_LATEST_S = 10.0;          // no tip by this many s after START -> stop waiting
    public static boolean TIP_CAM_SHOOT_IF_NO_TIP = true;  // ... then: true = shoot anyway + flower + park, false = keep pollen, park
    // camera picture (Tip Cam Tune: dpad up/down = exposure, left/right = gain, shows the allowed range)
    public static boolean TIP_CAM_MANUAL_EXPOSURE = true;  // true = fixed exposure + gain below (sharp tags, same every match)
    public static int TIP_CAM_EXPOSURE_MS = 9;             // short = no motion blur. Lower until tags drop out, then +2
    public static int TIP_CAM_GAIN = 60;                  // brightness boost: raise if the picture / tags are too dark
    public static int TIP_CAM_DECIMATION = 1;              // 1 = sees small far tags (slower), 2 = faster but shorter range
    // which detections count
    public static double TIP_CAM_MIN_MARGIN = 20;          // tag "decision margin" at least this (real tags ~40-100, junk < 15)
    public static int TIP_CAM_MAX_HAMMING = 1;             // bit errors allowed (0 = only perfect reads)
    public static double TIP_CAM_MIN_RANGE_IN = 15, TIP_CAM_MAX_RANGE_IN = 130;   // tag distance must be in this range
    public static int TIP_CAM_BASE_MIN_FRAMES = 10;        // INIT: a tag needs this many frames to have a baseline
    // only for the backup check (used when the camera saw NO tags during INIT): absolute tag height
    public static boolean TIP_CAM_USE_HEIGHT_BACKUP = true;
    public static double TIP_CAM_HEIGHT_IN = 17.0;         // lens height above the tiles (MEASURE)
    public static double TIP_CAM_PITCH_DEG = 20.0;         // lens tilted UP from level (MEASURE, Tip Cam Tune shows heights)
    public static boolean TIP_CAM_UPSIDE_DOWN = false;      // camera mounted upside down (picture rotated 180)
    public static double TIP_CAM_TIPPED_HEIGHT_IN = 5.0;  // backup: tag centre higher than this above the tiles = TIPPED
    // lens: 0 = SDK estimate (fine for the baseline check). From a 640x480 calibration: fx, fy, cx, cy in pixels.
    public static double TIP_CAM_FX = 0, TIP_CAM_FY = 0, TIP_CAM_CX = 0, TIP_CAM_CY = 0;

    public static double RED_DOWN_START_DELAY_S = 5;    // wait after START before the first shot (0 = none)

    // ==================== RED DOWN SUJAL (half tip CAM, redpaths/sankalp_red_down_half_tip_park_sujal) ====================
    // Start = shoot pose (31.75, 135.75, 180): side against the top wall, front to the red wall.
    // Preloads -> red DOWN hive (nearest), 55.0 in (turret pivot). Start delay + tip wait: RED_DOWN_START_DELAY_S, CAM_*.
    public static double RED_DOWN_SUJAL_TURRET_SHOOT = 0.207;   // 114.1 deg, COMPUTED - check on the field
    public static double RED_DOWN_SUJAL_SHOOTER_VEL = 1960;     // ticks/s, START VALUE (= red up shoot pose 2, 52.4 in) - tune
    public static double RED_DOWN_SUJAL_SHOOT_AT_S = 5.0;       // flywheel ON + shot this long after START (no tip wait), flywheel OFF before

    // ==================== BLUE UP 2 TIP PARK (bluepaths/sankalp_blue_up_2_tip_park = red up turned 180 deg) ====================
    // Started at the red numbers 2026-12-04 - tune on the blue side.
    // SHOOT POSE 1 = START (112.75, 132.75, 90): preloads -> blue UP hive (3 pollen), 50.8 in (computed aim 145.8 deg = 0.348)
    public static double BLUE_UP_TURRET_SHOOT1 = 0.375;
    public static double BLUE_UP_SHOOTER_VEL_SHOOT_POSE_1 = 1980;  // ticks/s
    // SHOOT POSE 2 = SHOOT (112.75, 8.75, 270): garden + flower pollen -> blue DOWN hive (nearest), 47.0 in (computed 217.4 deg = 0.666)
    public static double BLUE_UP_TURRET_SHOOT2 = 0.635;
    public static double BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2 = 1960;  // ticks/s

    // ==================== BLUE DOWN (full tip flower intake + park, half tip park) ====================
    // Start = shoot pose (112.75, 8.75, 270) = blue up SHOOT POSE 2 -> shots use BLUE_UP_TURRET_SHOOT2 + BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2
    public static double BLUE_DOWN_START_DELAY_S = 5;  // wait after START before the first shot (0 = none), same as red for now

    // ==================== HIVE CAM (half tip CAM autos, subsystems/HiveCamSubsystem) ====================
    // USB webcam (Hikvision) zip-tied on the turret, robot configuration name "Webcam 1". NOT used for aiming.
    // The CAM autos wait (after the start delay) until our target CELL has TIPPED UP, then shoot:
    //   red -> RED DOWN CELL tags 30-33,  blue -> BLUE DOWN CELL tags 38-41  (BIOBUZZ manual 9.9, 36h11, 3.25 in)
    // TIPPED UP = one of those tags seen with its centre at least CAM_TIP_HEIGHT_IN above the tiles,
    //             for CAM_TIP_CONFIRM_S in a row.  (manual 9.6: lowered CELL bottom ~25.5 in, raised CELL ~45 in+)
    // Tag height = CAM_HEIGHT_IN + forward * sin(CAM_PITCH_DEG) + up * cos(CAM_PITCH_DEG)   (camera-relative tag pose)
    // Measure these with the "Hive Cam Test" OpMode (validation/), Dashboard changes are LOST on restart.
    public static double CAM_HEIGHT_IN = 17.0;        // camera lens height above the tiles (MEASURE)
    public static double CAM_PITCH_DEG = 20.0;        // camera tilted UP from level, degrees (MEASURE)
    public static boolean CAM_UPSIDE_DOWN = true;     // camera mounted upside down (2026-12-04): flips the tag pose up / right signs
    public static double CAM_TIP_HEIGHT_IN = 52.0;     // 2026-12-04 (was 37); field read: tipped RED SCORING ~57.8 in    // tag centre higher than this = CELL raised (tipped up)
    public static double CAM_TIP_CONFIRM_S = 0.3;     // must stay "tipped" this long (no single-frame mistakes)
    public static double CAM_LATEST_SHOOT_S = 5.0;   // seconds after START: stop waiting for the tip (time left to shoot + park)
    public static boolean CAM_SHOOT_IF_NO_TIP = true; // no tip by CAM_LATEST_SHOOT_S: true = shoot anyway, false = just park
    // lens (Hikvision is not in the SDK calibration list): 0 = let the SDK estimate (heights less exact).
    // From a calibration at 640 x 480: fx, fy (pixels), cx, cy (image centre ~320, 240).
    public static double CAM_FX = 0, CAM_FY = 0, CAM_CX = 0, CAM_CY = 0;
    // detection range / reliability (as Matrix_2026 IvyCameraGlobals, SDK "ConceptAprilTagOptimizeExposure"):
    public static int CAM_DECIMATION = 1;             // 1 = finds small / far tags (SDK default 2 misses 3.25 in tags at 2+ tiles)
    public static boolean CAM_EXPOSURE_MANUAL = false; // false = camera auto exposure (blurry, washed-out tags)
    public static int CAM_EXPOSURE_MS = 6;            // short = sharp tags; lower until detection gets unreliable, then +1..2
    public static int CAM_GAIN = 200;                 // raise if the picture is too dark (range shown in Hive Cam Test)
    public static double CAM_SPINUP_TIMEOUT_S = 3.0;  // CAM autos: flywheel starts only after the tip -> max wait for speed

    // ==================== ALL AUTOS ====================
    public static double AUTO_SHOOT_EXTRA_S = 0.7;      // shot: after all 4 beams are clear, keep flap OPEN + feeding SLOW this long
                                                         // (pushes a 4th pollen stuck between feeder and shooter), then OFF + flap CLOSE
    public static double AUTO_SPINUP_TIMEOUT_S = 0.5;    // wait for flywheel speed, shoot anyway after this long
    public static double AUTO_GARDEN_INTAKE_S = 4.0;     // garden: after ARRIVING keep intaking until all 4 beams, at most this long
    public static double AUTO_FLOWER_INTAKE_S = 4.0;     // flower: after ARRIVING keep intaking until all 4 beams, at most this long
    public static double AUTO_SERVO2_UP_AT = 0.5;        // flower -> shoot: servo2 CLOSE (up) at this path fraction
    public static double AUTO_PATH_TIMEOUT_S = 4.0;      // short paths are cut off after this long (robot stuck)
    public static double AUTO_LONG_PATH_TIMEOUT_S = 10.0; // long paths (garden -> shoot, ~125 in + turn)
    public static double AUTO_TURN_TOLERANCE_DEG = 3.0;  // TurnCommand (turn on the spot) is done within this many deg
    public static double AUTO_TURN_TIMEOUT_S = 2.5;      // ... or after this long (raise it if the 180 turn is cut short)
    public static double AUTO_TURN_MAX_DPS = 500.0;      // TurnCommand: the heading target moves at most this fast (deg/s).
                                                         // Logs 2026-12-26: 300 -> turn 1.18 s, 500 -> 1.03 s, no overshoot in both.
                                                         // Lower = gentler; higher = faster (the robot can't go much above ~550).
    public static double AUTO_TURN_ACCEL_DPS2 = 1200.0;  // ... and speeds up / slows down at most this hard (deg/s^2)
    public static double AUTO_SETTLE_SPEED_IPS = 10.0;    // SettleCommand: robot counts as stopped below this speed (in/s)
    public static double AUTO_SETTLE_TURN_DPS = 10.0;    // ... and below this turn rate (deg/s)
    public static double AUTO_SETTLE_POS_IN = 1.0;       // ... and within this distance of the target (in)
    public static double AUTO_SETTLE_HEADING_DEG = 2.0;  // ... and within this heading of the target (deg)
    public static double AUTO_SETTLE_MAX_S = 0.7;        // ... or after this long anyway
    public static int AUTO_NUDGE_TIMES = 1;              // NudgeCommand (garden, after the yellow path): back out + in again this
                                                         // many times to pull stuck pollen in. 0 = no nudge. Skipped when full.
    public static double AUTO_NUDGE_BACK_IN = 3.0;       // ... how far it backs out (in), the way it drove in. Keep it small: 2-4
    public static double AUTO_NUDGE_WAIT_S = 0.4;        // ... wait this long after arriving first (pollen often goes in by itself)
    public static double AUTO_NUDGE_STEP_MAX_S = 0.4;    // ... each move (out / in) at most this long

    // old (not used by the red up auto)
    public static double AUTO_TURRET_PRELOAD = 0.5;
    public static double AUTO_TURRET_FLOWER = 0.5;
    public static double AUTO_SERVO2_DOWN_WAIT_S = 0.3;
}
