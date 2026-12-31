package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

/*
 * TELEOP 5 TURRET + SHOT SETTINGS (Dashboard "GlobalsTurret"). Used ONLY by:
 *   teleop/SimpleTeleOp5 ("Simple TeleOp 5 (Turret V5)"), subsystems/TurretSubsystem5, validation/TurretCalibration.
 * TeleOp 1 / 3 / 4 and every auto keep using GlobalsTeleOp - nothing there changes.
 *
 * IMPORTANT: Dashboard changes are LOST when the robot app restarts. When a value is good, write it here in the code.
 *
 * STEP ORDER (details: TurretCalibration header + the chat steps):
 *   1. TurretCalibration: T5_SERVO_LEFT_90 / _BACK / _RIGHT_90 / _MIN / _MAX   (measure, then type them in here)
 *   2. Measure the turret pivot (T5_PIVOT_FORWARD / _LEFT) with a tape
 *   3. TurretCalibration "aim check": the turret must point at the hive from the auto start pose
 *   4. TeleOp 5 TUNE MODE: 2-3 shots per distance -> the logs -> T5_DIST_n / T5_VEL_n / T5_HOOD_n
 *   5. T5_USE_SPEED_TABLE = true (and T5_USE_HOOD_TABLE if the hood helped)
 */
@Config
public class GlobalsTurret {

    // ==================== 1. SERVO MAP (measure with TurretCalibration) ====================
    // Turret angle = degrees from the robot FRONT, counter-clockwise + (seen from above): 90 left, 180 back, 270 right.
    // START VALUES = the old GlobalsTeleOp guesses (0.1 / 0.5 / 0.9) - NOT measured yet.
    public static double T5_SERVO_LEFT_90 = 0.1;    // servo when the turret points exactly at the robot's LEFT
    public static double T5_SERVO_BACK = 0.5;       // servo when the turret points exactly BACKWARDS
    public static double T5_SERVO_RIGHT_90 = 0.9;   // servo when the turret points exactly at the robot's RIGHT
    public static double T5_SERVO_MIN = 0.0;        // safe end (no wire pull, no hit) on one side
    public static double T5_SERVO_MAX = 1.0;        // safe end on the other side

    // ==================== 2. TURRET PIVOT (tape measure, robot centre = the Pedro pose point) ====================
    public static double T5_PIVOT_FORWARD = -3.55;  // in, + = towards the robot FRONT (old value: 3.55 behind the centre)
    public static double T5_PIVOT_LEFT = 0;         // in, + = towards the robot LEFT

    // ==================== AIM CORRECTIONS ====================
    public static double T5_TRIM_DEG = 0;           // added to EVERY aim, + = more counter-clockwise (left)
    public static boolean T5_USE_HIVE_TRIM = true;  // each hive keeps its own trim (GP2 X saves the nudge into it)
    public static double T5_RED_UP_TRIM = 0, T5_RED_DOWN_TRIM = 0;     // deg, + = left
    public static double T5_BLUE_UP_TRIM = 0, T5_BLUE_DOWN_TRIM = 0;
    public static double T5_NUDGE_STEP_DEG = 2;     // GP2 dpad left / right: nudge per press

    // ==================== TRACKING ====================
    public static boolean T5_TRACK_AT_START = true; // tracking ON at START
    public static double T5_WRITE_TOL = 0.002;      // skip smaller servo moves (less jitter)
    public static double T5_MAX_HEADING_JUMP = 0.5; // rad per loop; bigger = bad pose reading, turret holds
    public static double T5_DIST_FILTER = 0.3;      // 0..1 low-pass on the hive distance (1 = none) for the tables

    // ==================== 4. SPEED + HOOD TABLE (distance = turret pivot -> hive, inches) ====================
    // Filled in from TUNE MODE logs. Distances must go UP. Between points: straight line. Outside: the end value.
    // Auto reference (hood 0.55 unless said): ~44 in -> 2000 (preload), ~52 in -> 1950 (shot 2), ~38 in -> 1900 at hood 0.60.
    public static boolean T5_USE_SPEED_TABLE = false;   // false = GlobalsTeleOp.SHOOTER_V1_VELOCITY (like TeleOp 1)
    public static boolean T5_USE_HOOD_TABLE = false;    // false = GlobalsTeleOp.HOOD_POS
    public static int T5_TABLE_POINTS = 6;              // points used (2..6)
    public static double T5_DIST_1 = 30, T5_VEL_1 = 1900, T5_HOOD_1 = 0.55;
    public static double T5_DIST_2 = 45, T5_VEL_2 = 1900, T5_HOOD_2 = 0.55;
    public static double T5_DIST_3 = 60, T5_VEL_3 = 1900, T5_HOOD_3 = 0.55;
    public static double T5_DIST_4 = 75, T5_VEL_4 = 1900, T5_HOOD_4 = 0.55;
    public static double T5_DIST_5 = 90, T5_VEL_5 = 1900, T5_HOOD_5 = 0.55;
    public static double T5_DIST_6 = 105, T5_VEL_6 = 1900, T5_HOOD_6 = 0.55;
    public static double T5_VEL_TRIM = 0;               // ticks/s added to every table speed
    public static double T5_VEL_WRITE_TOL = 10;         // new table speed only sent past this (ticks/s)
    public static double T5_HOOD_WRITE_TOL = 0.003;     // new hood only sent past this

    // ==================== TUNE MODE (fill the table) ====================
    public static boolean T5_TUNE_MODE = false;         // true at START = GP2 sticks set speed / hood, A / LB / RB mark shots
    public static double T5_TUNE_VEL_STEP = 20;         // GP2 right stick up / down: speed per push
    public static double T5_TUNE_HOOD_STEP = 0.01;      // GP2 left stick up / down: hood per push

    // ==================== SHOOTING ====================
    public static boolean T5_READY_GATE = true;         // LB shoots only when the flywheel is within T5_READY_TOL
    public static double T5_READY_TOL = 30;             // ticks/s

    // ==================== BATTERY COMPENSATION (same as the V5 autos) ====================
    // kF = SHOOTER_V1_kF x T5_COMP_REF_V / INIT battery, worked out ONCE at START, fixed for the whole TeleOp.
    public static boolean T5_BATT_COMP = true;
    public static double T5_COMP_REF_V = 13.3;
    public static double T5_COMP_MAX = 0.10;

    // ==================== LOG (Control Hub /sdcard/FIRST/robotlogs/teleop5_<date_time>.csv) ====================
    public static boolean T5_LOG = true;
    public static double T5_LOG_HZ = 20;                // rows per second (every loop while SHOOTING)
}
