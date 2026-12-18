package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;

/*
 * simple1 - TELEOP numbers (Simple TeleOp 1 + Simple TeleOp 2), FTC Dashboard: "GlobalsTeleOp".
 * Autonomous-only numbers are in GlobalsAuto. (Was "Globals" until 2026-12-03.)
 *
 * Sections:
 *   USED by TeleOp 1 / 2   - live values, tune these
 *   NOT used by TeleOp 1 / 2 - still referenced by code that compiles (disabled TeleOp 0, base classes),
 *                              so they must stay; changing them does nothing in TeleOp 1 / 2
 *   commented out          - not used anywhere any more
 * Dashboard changes are LOST on restart - type good values in here.
 */
@Config
public class GlobalsTeleOp {

    // =====================================================================================
    //                            USED by TeleOp 1 / TeleOp 2
    // =====================================================================================

    // ==================== DRIVE ====================
    public static double STRAFE_SPEED = 1.0;
    public static double TURN_SPEED = 0.6;

    // ==================== INTAKE + FEEDER (intake pulls IN with NEGATIVE power) ====================
    public static double INTAKE_POWER = 1.0;        // cycle: intaking
    public static double FEEDER_POWER = 0.8;
    public static double REVERSE_POWER = 0.6;       // X held (eject)
    public static double PURGE_POWER = 1.0;         // dpad right
    public static double SLOW_INTAKE_POWER = 0.8;   // shooting step (INTAKE.SLOW)
    public static double SLOW_FEEDER_POWER = 0.8;   // shooting step (FEEDER.SLOW)

    // ==================== SHOOTER MOTORS (both drive ONE flywheel since 2026-12-03) ====================
    public static boolean SHOOTER1_REVERSED = false;
    public static boolean SHOOTER2_REVERSED = false;
    public static boolean SHOOTER1_ENCODER_REVERSED = false;   // only used for SOFTWARE reads (TeleOp 2, TeleOp 1 fallback)
    public static boolean SHOOTER2_ENCODER_REVERSED = false;

    // ==================== SHOOTER - TELEOP 7 (hub / internal velocity PIDF) ====================
    // Hub PIDF units (REV hub): F = 32767 / max ticks per second.  goBILDA 6000 rpm = 28 ticks/rev
    // -> ~2800 ticks/s at full power -> F ~ 11.7. Start: P = 0.1 * F, I = 0.1 * P, D = 0.
    // ONE flywheel -> ONE target + ONE PIDF, sent to BOTH motors (they can never fight).
    // Tune in TeleOp 1, changes are sent to the hub right away.
    // History: 2026-11-28 kF 11.30, kP 1.13, kI 0.113, kD 0 (two flywheels); then kP 40, kD 0.1, kF 12.5.
    public static double SHOOTER_V1_VELOCITY = 1900;   // ticks/s (both motors)
    public static double SHOOTER_V1_kP = 40;
    public static double SHOOTER_V1_kI = 0;
    public static double SHOOTER_V1_kD = 0.1;
    public static double SHOOTER_V1_kF = 12.5;
    // which motor uses the HUB PID (false = SOFTWARE fallback with SHOOTER1_k* / SHOOTER2_k* below)
    public static boolean SHOOTER_V1_1_HUB_PID = true;
    public static boolean SHOOTER_V1_2_HUB_PID = true;
    public static double SHOOTER_V1_RUNAWAY_TPS = 150;   // hub PID on + reading this far BACKWARDS ...
    public static double SHOOTER_V1_RUNAWAY_S = 0.3;     // ... this long -> that motor switches to software PIDF
    public static double SHOOTER_READY_TOL = 15;       // TeleOp 1 "Shooter Ready": |error| under this (ticks/s)
    // TeleOp 1 SOFTWARE fallback only (a motor with SHOOTER_V1_n_HUB_PID = false or a tripped runaway)
    public static double SHOOTER1_kP = 0.001, SHOOTER1_kI = 0, SHOOTER1_kD = 0, SHOOTER1_kF = 0.00038;
    public static double SHOOTER2_kP = 0.001, SHOOTER2_kI = 0, SHOOTER2_kD = 0, SHOOTER2_kF = 0.0003765;
    public static double SHOOTER_I_MAX = 0.2;
    public static boolean SHOOTER_VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 12.0;

    // ==================== SHOOTER - TELEOP 8 (kS + kV + kP, voltage comp) ====================
    // power = [kS + kV*target + kP*(target - velocity)] * (SHOOTER_V2_NOMINAL_VOLTAGE / battery V), 0..1
    // velocity = average of both encoders, the SAME power goes to both motors.
    // kS / kV were tuned with two flywheels (hold 1200 at ~0.43 power) - re-check kV with "kV estimate".
    public static double SHOOTER_V2_VELOCITY = 1900;     // ticks/s
    public static double SHOOTER_V2_kS = 0.05;           // power, just overcomes friction
    public static double SHOOTER_V2_kV = 0.000325;       // power per ticks/s
    public static double SHOOTER_V2_kP = 0.0015;         // power per ticks/s of error
    public static boolean SHOOTER_V2_VOLTAGE_COMP = true;
    public static double SHOOTER_V2_NOMINAL_VOLTAGE = 12.5; // volts the kS / kV were tuned at
    public static double SHOOTER_V2_VOLTAGE_FILTER = 0.1;  // 0..1 low-pass on battery voltage
    public static double SHOOTER_V2_READY_TOL = 40;        // ticks/s: |error| under this = at speed ("Shooter Ready")
    public static double SHOOTER_V2_DROP_DETECT = 60;      // ticks/s: error over this after being ready = a shot (log)
    // removed 2026-12-03 (TeleOp 2 simplified to kS + kV + kP):
    // public static double SHOOTER_V2_kD = 0.0;
    // public static double SHOOTER_V2_D_FILTER = 0.3;
    // public static boolean SHOOTER_V2_BOOST_ENABLED = true;
    // public static double SHOOTER_V2_BOOST_ENTER = 100;
    // public static double SHOOTER_V2_BOOST_EXIT = 70;
    // public static double SHOOTER_V2_BOOST_POWER = 0.80;

    // ==================== SERVOS ====================
    public static double FLAP_OPEN = 0.5;     // pollen can pass into the shooter
    public static double FLAP_CLOSE = 0.85;   // feeder blocked
    public static double SERVO2_OPEN = 0.835;
    public static double SERVO2_CLOSE = 0.13;
    public static double HOOD_POS = 0.55;
    public static double HOOD2_TRIM = 0.0;
    public static double ADJUST_POS = 0.7584;
    public static double TURRET_V1_POS = 0.5;   // TeleOp 1 / 2 + autos (sent once, again only if this value changes)

    // ==================== TURRET TRACKING (TeleOp 3, TurretSubsystem) ====================
    // Turret angle = degrees from the robot FRONT, counter-clockwise + (left = +90, back = 180, right = 270).
    // Servo (both turret servos get the same position), piecewise linear, measured 2026-12-03:
    public static double TURRET_LEFT_90 = 0.1;    // servo at +90  (robot's left)
    public static double TURRET_BACK = 0.5;       // servo at 180  (robot's back)
    public static double TURRET_RIGHT_90 = 0.9;   // servo at 270  (robot's right)
    public static double TURRET_SERVO_MIN = 0.0;  // soft limits - 0.0 = +67.5 deg, 1.0 = 292.5 deg with the map above
    public static double TURRET_SERVO_MAX = 1.0;  //   (the front 135 deg can't be reached -> nearest limit, AT LIMIT)
    public static double TURRET_TRIM_DEG = 0;     // small aim correction, + = more counter-clockwise (left)
    // turret pivot from the robot centre (robot 17.5 long x 11.5 wide, pivot 5.2 in from the back, centred)
    public static double TURRET_OFFSET_FORWARD = -3.55;   // + = towards the robot front (8.75 - 5.2 = 3.55 behind)
    public static double TURRET_OFFSET_LEFT = 0;          // + = towards the robot left
    public static double TURRET_WRITE_TOL = 0.002;        // skip tiny servo writes (less jitter)
    public static double TURRET_MAX_HEADING_JUMP = 0.5;   // rad per loop; bigger = bad pose reading, ignored
    // goals (field inches, Pedro 141.5 x 141.5, (0,0) bottom-left) - two hives per alliance (BiobuzzV1)
    // UP = the alliance's hive with 3 pollen (field diagram). For RED that is the LOWER one (smaller y),
    // for BLUE the upper one - the field is the same after a 180 deg turn. Red swapped 2026-12-04:
    // checked with the red up auto start (28.75, 8.75, 270): aiming at (57.75, 52.53) = servo 0.341, as measured.
    public static double RED_UP_X = 57.75, RED_UP_Y = 52.53;
    public static double RED_DOWN_X = 57.75, RED_DOWN_Y = 85.59;
    public static double BLUE_UP_X = 84.19, BLUE_UP_Y = 87.14;
    public static double BLUE_DOWN_X = 84.19, BLUE_DOWN_Y = 49.61;
    public static double HIVE_HALF_Y = 70.75;    // NOT USED since 2026-12-04 (goal mode AUTO now picks the NEAREST hive)
    // field-centric "forward" = away from the drivers: RED drivers at x = 0, BLUE at x = 141.5
    public static double RED_DRIVER_DEG = 0;      // field heading the RED drivers look along
    public static double BLUE_DRIVER_DEG = 180;
    // pose resets (field inches / degrees). START = alliance start when no auto pose is saved.
    // Corners use the robot size: 17.5 long, 11.5 wide, pushed into the corner facing along x.
    public static double RED_START_X = 53.38, RED_START_Y = 9.2, RED_START_H = 90;
    public static double BLUE_START_X = 88.12, BLUE_START_Y = 132.3, BLUE_START_H = -90;
    public static double RED_CORNER1_X = 8.75, RED_CORNER1_Y = 5.75, RED_CORNER1_H = 0;        // bottom-left
    public static double RED_CORNER2_X = 8.75, RED_CORNER2_Y = 135.75, RED_CORNER2_H = 0;      // top-left
    public static double BLUE_CORNER1_X = 132.75, BLUE_CORNER1_Y = 135.75, BLUE_CORNER1_H = 180; // top-right
    public static double BLUE_CORNER2_X = 132.75, BLUE_CORNER2_Y = 5.75, BLUE_CORNER2_H = 180;   // bottom-right
    public static boolean USE_AUTO_END_POSE = true;   // TeleOp 3 starts from where the last auto ended

    // ==================== BEAMS ====================
    public static boolean B1_BROKEN_WHEN_LOW = true;
    public static boolean B2_BROKEN_WHEN_LOW = true;
    public static boolean B3_BROKEN_WHEN_LOW = true;
    public static boolean B4_BROKEN_WHEN_LOW = true;

    // ==================== CYCLE (TeleOp 1 / 2 and the autos, all 4 beams) ====================
    public static double ALL_BROKEN_S = 0.07;      // b1-b4 broken this long = FULL, intake + feeder OFF
    public static double FEED_DELAY_S = 0.15;      // shot: flap opens, feeding starts this much later
    public static double CLEAR_S = 0.5;            // shot ends when b1-b4 are clear this long
    public static double SHOT_MAX_S = 2.0;         // shot ends anyway after this long, even with pollen inside
    public static boolean AUTO_NEXT_CYCLE = true;  // after a shot start intaking by itself

    // =====================================================================================
    //          NOT used by TeleOp 1 / 2 - kept because other compiling code still reads them
    // =====================================================================================
    public static double SHOOT_INTAKE_POWER = 1.0;  // INTAKE.SHOOT (TeleOp 0 only; 1/2 use SLOW)
    public static double SHOOT_FEEDER_POWER = 0.95; // FEEDER.SHOOT (TeleOp 0 only)
    public static double SHOOTER_VELOCITY = 1110;   // base ShooterSubsystem software PIDF (TeleOp 0 only)
    public static double TURRET_POS = 0.5;          // base ShooterSubsystem turret (TeleOp 0 only; 1/2 use TURRET_V1_POS)
}
