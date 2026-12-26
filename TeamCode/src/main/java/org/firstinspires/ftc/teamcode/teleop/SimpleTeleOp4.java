package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.hardware.SafePose;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.ALL_BROKEN_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.AUTO_NEXT_CYCLE;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.CLEAR_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kD;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kF;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kI;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kP;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOT_MAX_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.STRAFE_SPEED;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.TURN_SPEED;
import static org.firstinspires.ftc.teamcode.tele_sequences.InitSequence.initSequence;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.autopaths.redpaths.sankalp_red_up_2_tip_park;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.hardware.GlobalsAuto;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.PoseStore;

/*
 * ========================= SIMPLE TELEOP 4 TEST (copy of TeleOp 3 + shoot poses + TEST MODE) =========================
 *
 * Copy of Simple TeleOp 3 (2026-12-04) for finding auto turret / shooter numbers on the auto shoot poses.
 * TeleOp 3 itself is unchanged. Extra: GP2 left / right stick click = red up shoot pose 1 / 2, GP2 Y = TEST MODE.
 *
 * = "Simple TeleOp 1 (Cycles, hub PIDF)" + odometry turret tracking (TurretSubsystem, port of
 *   BiobuzzV1 turret1_ss / Turret1SSTest). Everything else (cycle, shooter, intake) is TeleOp 1.
 *   - REAL field pose: starts from the last auto's end pose (USE_AUTO_END_POSE), otherwise the
 *     alliance START pose (GlobalsTeleOp RED_/BLUE_START_*). Reset it with the corner / start buttons.
 *   - Turret aims at the alliance hive (UP / DOWN, BiobuzzV1 coordinates) around the robot BACK:
 *     0.1 = left 90, 0.5 = back, 0.9 = right 90 (GlobalsTeleOp TURRET_*). Front dead zone = AT LIMIT.
 *   - Field centric from the DRIVER's view: RED drivers at x = 0, BLUE at x = 141.5.
 * POLLEN only, no limit switches.
 *
 * THE CYCLE
 *   INTAKING  (RB, or auto after a shot)  flap CLOSED, intake ON, feeder ON
 *     b2 broken                         -> LOADING: intake + feeder keep running, shooter ON (first cycle)
 *   LOADING
 *     b2 + b3 broken                    -> feeder OFF (intake keeps running; feeder ON again if b2 / b3 clears)
 *     b1 + b2 + b3 + b4 broken ALL_BROKEN_S -> FULL: intake + feeder OFF
 *   FULL / LOADING / INTAKING
 *     LB (shooter must be ON)           -> SHOOTING: flap OPEN, after FEED_DELAY_S intake + feeder SLOW (0.5)
 *   SHOOTING
 *     all 4 beams clear CLEAR_S (or SHOT_MAX_S) -> INTAKING again (AUTO_NEXT_CYCLE) or IDLE
 *   All timings + powers: GlobalsTeleOp (Dashboard "GlobalsTeleOp").
 *
 * ---------------------------------- INIT (gamepad 1) ----------------------------------
 *   BACK   init sequence (everything OFF, flap + servo2 CLOSED, hood / turret set). Runs at START if skipped.
 *   X      field centric <-> robot centric
 *   Y      current monitor ON / OFF          (default OFF)
 *   RB/LB  alliance RED / BLUE  (an auto sets it already)
 *
 * ---------------------------------- GAMEPAD 1 ----------------------------------
 *   Left stick drive, right stick x turn
 *   RB      start a cycle / stop it          LB      shoot (shooter ON) / stop the shot
 *   X hold  eject: reverse intake + feeder, flap OPEN (back to the cycle's flap on release)
 *                                            B       shooter ON / OFF
 *   BACK    everything OFF (init sequence)   Dpad left  stop (IDLE)   Dpad right  purge
 *   Dpad up / down   servo2 close / open
 *   Right stick click  pose reset: corner 1   (RED bottom-left / BLUE top-right, facing along x)
 *   Left stick click   pose reset: corner 2   (RED top-left / BLUE bottom-right)
 *                      push the robot into that corner first (GlobalsTeleOp *_CORNER*_*)
 *
 * ---------------------------------- GAMEPAD 2 (turret) ----------------------------------
 *   Dpad up     tracking ON / OFF (OFF = turret to the back, 180 deg)
 *   Dpad right  goal mode AUTO -> FORCE_UP -> FORCE_DOWN
 *   Dpad down   tracking OFF, turret to the back
 *   B           pose reset: alliance START pose
 *   A           reset peak currents (current monitor ON)
 *   Left stick click   pose reset: RED UP SHOOT POSE 1 = auto START (28.75, 8.75, 270)  -> red UP hive
 *   Right stick click  pose reset: RED UP SHOOT POSE 2 = auto SHOOT (28.75, 132.75, 90) -> red DOWN hive
 *                      (place the robot there first: pose 1 front on the bottom wall, pose 2 front on the top wall,
 *                       robot centre 28.75 in from the red wall)
 *   Y           turret / shooter TEST MODE on / off (off = tracking back to how it was)
 *   in TEST MODE only (tracking paused, the turret buttons above are off):
 *   Dpad left / right   turret servo - / + 0.01      LB / RB   turret servo - / + 0.001
 *   Dpad up / down      shooter velocity + / - 20 ticks/s
 *   X                   turret to the computed aim for the NEAREST hive
 *   LINKED TO GlobalsAuto: after a shoot pose button, TEST MODE uses AND changes that pose's numbers
 *     shoot pose 1 -> RED_UP_TURRET_SHOOT1 + RED_UP_SHOOTER_VEL_SHOOT_POSE_1,  shoot pose 2 -> ..._SHOOT2 + ..._VEL_SHOOT_POSE_2
 *     (Dashboard edits of those apply right away too). Any other pose reset -> TeleOp values
 *     (turret free, SHOOTER_V1_VELOCITY). Changes are LOST on restart - type the final values into GlobalsAuto.
 */
@TeleOp(name = "Simple TeleOp 4 (Test: shoot poses, turret + shooter)", group = "simple1")
public class SimpleTeleOp4 extends CommandOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();

    IntakeSubsystem intakeSS;
    ShooterSubsystem1 shooterSS;

    public Follower follower;

    private Gamepad currentGamepad1;
    private Gamepad currentGamepad2;
    private Gamepad previousGamepad1;
    private Gamepad previousGamepad2;

    TurretSubsystem turretSS;
    private String lastReset = "-";

    // ---------------- turret / shooter test mode (gamepad 2 Y) ----------------
    private static final double TURRET_STEP = 0.01, TURRET_FINE_STEP = 0.001, SHOOTER_STEP = 20;
    private boolean turretTest = false;
    private int shootPose = 0;   // 0 = none (TeleOp values), 1 / 2 = red up shoot pose -> GlobalsAuto values
    private boolean trackingBeforeTest = false;
    private double testTurretPos = Double.NaN;
    private double testSentPos = Double.NaN;

    public enum Cycle { IDLE, INTAKING, LOADING, FULL, SHOOTING, PURGE }

    private Cycle cycle = Cycle.IDLE;
    private int cycleCount = 0;
    private boolean shooterOn = false;
    private boolean fieldCentric = false;
    private boolean currentMonitor = false;
    private boolean initDone = false;
    private boolean firstLoop = true;

    private double dip1 = Double.MAX_VALUE, dip2 = Double.MAX_VALUE;   // shot dip (tuning)
    private boolean wasShooting = false;
    private String lbNote = "";

    private boolean b1, b2, b3, b4;

    private boolean lastAppliedShooterOn = false;
    private IntakeSubsystem.INTAKE lastAppliedIntake = null;
    private IntakeSubsystem.FEEDER lastAppliedFeeder = null;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime allBrokenTimer = new ElapsedTime();
    private final ElapsedTime allClearTimer = new ElapsedTime();
    private boolean allBrokenLast = false, allClearLast = false;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;
    private double maxLoopMs = 0;

    // ---------------- current monitor ----------------
    private static final double CURRENT_READ_MS = 100;
    private static final String[] MOTOR_NAMES = {"fl", "fr", "bl", "br", "intake", "feeder", "shooter1", "shooter2"};
    private final DcMotorEx[] currentMotors = new DcMotorEx[MOTOR_NAMES.length];
    private final double[] motorAmps = new double[MOTOR_NAMES.length];
    private final double[] motorPeakAmps = new double[MOTOR_NAMES.length];
    private double totalAmps = 0, totalPeakAmps = 0;
    private final ElapsedTime currentTimer = new ElapsedTime();

    @Override
    public void initialize() {

        CommandScheduler.getInstance().reset();

        currentGamepad1 = new Gamepad();
        currentGamepad2 = new Gamepad();
        previousGamepad1 = new Gamepad();
        previousGamepad2 = new Gamepad();

        robot.init(hardwareMap);                     // bulk caching MANUAL
        intakeSS = new IntakeSubsystem(robot);       // SubsystemBase registers itself (periodic runs)
        shooterSS = new ShooterSubsystem1(robot);   // hub PIDF flywheel
        turretSS = new TurretSubsystem(robot);      // odometry turret tracking

        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            currentMotors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, startPoseText());   // final start pose is set again at START (alliance may change)
        follower.update();

        while (opModeInInit()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();

            previousGamepad1.copy(currentGamepad1);
            previousGamepad2.copy(currentGamepad2);
            currentGamepad1.copy(gamepad1);
            currentGamepad2.copy(gamepad2);

            if (currentGamepad1.back && !previousGamepad1.back) {
                schedule(initSequence(intakeSS, shooterSS));
                initDone = true;
            }
            if (currentGamepad1.x && !previousGamepad1.x) {
                fieldCentric = !fieldCentric;
            }
            if (currentGamepad1.y && !previousGamepad1.y) {
                currentMonitor = !currentMonitor;
            }

            if (currentGamepad1.right_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.RED);
            if (currentGamepad1.left_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);

            telemetry.addLine("Simple TeleOp 4 TEST (shoot poses + turret / shooter test) - POLLEN only");
            telemetry.addData("Alliance (RB red / LB blue)", RobotHardware.getAlliance());
            Pose sp = startPoseText();
            telemetry.addData("Start pose", "%s  x %.1f  y %.1f  h %.0f deg", startSource(), sp.x(), sp.y(), Math.toDegrees(sp.heading()));
            telemetry.addData("Init sequence (BACK)", initDone ? "Initialized" : "not yet (runs at START)");
            telemetry.addData("Drive (X)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
            telemetry.addData("Current monitor (Y)", currentMonitor ? "ON" : "OFF");
            if (PoseStore.autoEndPose == null || !GlobalsTeleOp.USE_AUTO_END_POSE) {
                telemetry.addLine("No auto pose: put the robot on the alliance START pose (or reset at a corner after START)");
            }
            telemetry.update();
        }

        // ---------------- START: the real field pose ----------------
        Pose auto = GlobalsTeleOp.USE_AUTO_END_POSE ? PoseStore.take() : null;
        if (auto != null) {
            SafePose.set(hardwareMap, follower, auto);
            lastReset = "auto end pose";
        } else {
            SafePose.set(hardwareMap, follower, allianceStartPose());
            lastReset = "alliance start pose";
        }
        follower.update();
        turretSS.poseWasReset();
    }

    // =====================================================================================
    //                                   POSE HELPERS
    // =====================================================================================

    private Pose allianceStartPose() {
        return RobotHardware.isRed()
                ? new Pose(GlobalsTeleOp.RED_START_X, GlobalsTeleOp.RED_START_Y, Math.toRadians(GlobalsTeleOp.RED_START_H))
                : new Pose(GlobalsTeleOp.BLUE_START_X, GlobalsTeleOp.BLUE_START_Y, Math.toRadians(GlobalsTeleOp.BLUE_START_H));
    }

    /** What START will use (for the INIT screen) - does not consume the saved auto pose. */
    private Pose startPoseText() {
        if (GlobalsTeleOp.USE_AUTO_END_POSE && PoseStore.autoEndPose != null) return PoseStore.autoEndPose;
        return allianceStartPose();
    }

    private String startSource() {
        return GlobalsTeleOp.USE_AUTO_END_POSE && PoseStore.autoEndPose != null ? "AUTO END" : "ALLIANCE START";
    }

    /** Sets the pose to one of the current alliance's two corners. corner1 = right stick, corner2 = left stick. */
    private void cornerReset(boolean corner1) {
        boolean red = RobotHardware.isRed();
        double x, y, h;
        if (red) {
            x = corner1 ? GlobalsTeleOp.RED_CORNER1_X : GlobalsTeleOp.RED_CORNER2_X;
            y = corner1 ? GlobalsTeleOp.RED_CORNER1_Y : GlobalsTeleOp.RED_CORNER2_Y;
            h = corner1 ? GlobalsTeleOp.RED_CORNER1_H : GlobalsTeleOp.RED_CORNER2_H;
        } else {
            x = corner1 ? GlobalsTeleOp.BLUE_CORNER1_X : GlobalsTeleOp.BLUE_CORNER2_X;
            y = corner1 ? GlobalsTeleOp.BLUE_CORNER1_Y : GlobalsTeleOp.BLUE_CORNER2_Y;
            h = corner1 ? GlobalsTeleOp.BLUE_CORNER1_H : GlobalsTeleOp.BLUE_CORNER2_H;
        }
        SafePose.set(hardwareMap, follower, new Pose(x, y, Math.toRadians(h)));
        turretSS.poseWasReset();
        shootPose = 0;
        lastReset = String.format(java.util.Locale.US, "%s corner %d (%.1f, %.1f, %.0f)", red ? "RED" : "BLUE", corner1 ? 1 : 2, x, y, h);
    }

    @Override
    public void run() {

        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        if (!firstLoop && loopMs > maxLoopMs) {   // the first loop is always slow - not counted
            maxLoopMs = loopMs;
        }

        // ---------------- First loop after START ----------------
        if (firstLoop) {
            firstLoop = false;
            if (!initDone) {
                schedule(initSequence(intakeSS, shooterSS));
                initDone = true;
            }
            currentTimer.reset();
        }

        robot.clearBulkCache();
        CommandScheduler.getInstance().run();   // subsystem periodic(): flywheel PIDF, intake / feeder powers

        // ---------------- Hood / adjust every loop (the turret is TurretSubsystem's job here) ----------------
        shooterSS.updateState(ShooterSubsystem.HOOD.POLLEN);

        previousGamepad1.copy(currentGamepad1);
        previousGamepad2.copy(currentGamepad2);
        currentGamepad1.copy(gamepad1);
        currentGamepad2.copy(gamepad2);

        // ---------------- Beams ----------------
        b1 = robot.isB1Broken();
        b2 = robot.isB2Broken();
        b3 = robot.isB3Broken();
        b4 = robot.isB4Broken();

        // ---------------- Drive ----------------
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(gamepad1.left_stick_x) * STRAFE_SPEED;
        double turn = deadzone(gamepad1.right_stick_x) * TURN_SPEED;
        // field centric from the DRIVER's view: subtract the direction the alliance's drivers look along
        double driverRad = Math.toRadians(RobotHardware.isRed() ? GlobalsTeleOp.RED_DRIVER_DEG : GlobalsTeleOp.BLUE_DRIVER_DEG);
        double heading = fieldCentric ? follower.pose().heading() - driverRad : 0;
        // Pedro wants: strafe LEFT + and turn COUNTER-clockwise +, so strafe and turn are flipped
        follower.manual(ManualDrive.fieldCentric(forward, -strafe, -turn, heading));
        follower.update();

        // ---------------- Turret tracking (every loop, after the pose update) ----------------
        turretSS.update(follower.pose());

        // ---------------- Pose resets ----------------
        if (currentGamepad1.right_stick_button && !previousGamepad1.right_stick_button) {
            cornerReset(true);
        }
        if (currentGamepad1.left_stick_button && !previousGamepad1.left_stick_button) {
            cornerReset(false);
        }
        if (currentGamepad2.b && !previousGamepad2.b) {
            SafePose.set(hardwareMap, follower, allianceStartPose());
            turretSS.poseWasReset();
            lastReset = "alliance start pose";
            shootPose = 0;
        }
        if (currentGamepad2.left_stick_button && !previousGamepad2.left_stick_button) {
            shootPoseReset(sankalp_red_up_2_tip_park.START, "RED UP shoot pose 1 (auto start)", 1);
        }
        if (currentGamepad2.right_stick_button && !previousGamepad2.right_stick_button) {
            shootPoseReset(sankalp_red_up_2_tip_park.SHOOT, "RED UP shoot pose 2 (auto shoot)", 2);
        }

        // ---------------- Turret / shooter TEST MODE (gamepad 2) ----------------
        updateTurretTest();

        // ---------------- Turret buttons (gamepad 2, not in TEST MODE) ----------------
        if (!turretTest) {
            if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
                turretSS.setTracking(!turretSS.tracking);
            }
            if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
                turretSS.cycleGoalMode();
            }
            if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
                turretSS.toBack();
            }
        }

        // ---------------- Everything off ----------------
        if (currentGamepad1.back && !previousGamepad1.back) {
            shooterOn = false;
            intakeSS.reversing = false;
            schedule(initSequence(intakeSS, shooterSS));
            setCycle(Cycle.IDLE);
            lastAppliedIntake = IntakeSubsystem.INTAKE.OFF;   // init sequence already set these
            lastAppliedFeeder = IntakeSubsystem.FEEDER.OFF;
            lastAppliedShooterOn = false;
        }

        // ---------------- Cycle start / stop (RB) ----------------
        if (currentGamepad1.right_bumper && !previousGamepad1.right_bumper) {
            if (cycle == Cycle.INTAKING || cycle == Cycle.LOADING || cycle == Cycle.PURGE) {
                toIdle();
            } else if (cycle != Cycle.SHOOTING) {
                startCycle();
            }
        }

        // ---------------- Shoot (LB, only with the shooter running) ----------------
        if (currentGamepad1.left_bumper && !previousGamepad1.left_bumper) {
            if (cycle == Cycle.SHOOTING) {
                toIdle();
            } else if (!shooterOn) {
                lbNote = "LB ignored - shooter is OFF (press B)";
            } else {
                schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.OPEN));
                setCycle(Cycle.SHOOTING);
            }
        }

        // ---------------- Reverse / eject (X hold): flap OPEN while held ----------------
        intakeSS.reversing = currentGamepad1.x;
        if (currentGamepad1.x && !previousGamepad1.x) {
            schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.OPEN));
        }
        if (!currentGamepad1.x && previousGamepad1.x) {
            // X released: flap back to what the cycle needs (open only while shooting / purging)
            boolean open = cycle == Cycle.SHOOTING || cycle == Cycle.PURGE;
            schedule(shooterSS.FLAPCommand(open ? ShooterSubsystem.FLAP.OPEN : ShooterSubsystem.FLAP.CLOSE));
        }

        // ---------------- Manual shooter on/off (B) ----------------
        if (currentGamepad1.b && !previousGamepad1.b) {
            shooterOn = !shooterOn;
            if (!shooterOn && cycle == Cycle.SHOOTING) toIdle();
        }

        // ---------------- Stop / purge ----------------
        if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
            toIdle();
        }
        if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right
                && (cycle == Cycle.IDLE || cycle == Cycle.FULL)) {
            schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.OPEN));
            setCycle(Cycle.PURGE);
        }

        // ---------------- Servo2 ----------------
        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            schedule(shooterSS.SERVO2Command(ShooterSubsystem.SERVO2.CLOSE));
        }
        if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
            schedule(shooterSS.SERVO2Command(ShooterSubsystem.SERVO2.OPEN));
        }

        // ---------------- Peak current reset (gamepad 2 A) ----------------
        if (currentMonitor && currentGamepad2.a && !previousGamepad2.a) {
            resetPeakCurrents();
        }

        // ---------------- Cycle (beams) ----------------
        updateBeamTimers();
        updateCycle();

        // ---------------- Apply shooter only on change ----------------
        if (shooterOn != lastAppliedShooterOn) {
            schedule(shooterSS.SHOOTERCommand(shooterOn ? ShooterSubsystem.SHOOTER.ON : ShooterSubsystem.SHOOTER.OFF));
            lastAppliedShooterOn = shooterOn;
        }

        // ---------------- Apply intake / feeder only on change ----------------
        applyIntakeFeeder();

        readMotorCurrents();

        telemetry.addData("Loop ms", loopMs);
        telemetry.addData("Loop max", maxLoopMs);
        telemetry.addData("Hz", loopMs > 0 ? 1000.0 / loopMs : 0);
        telemetry.addLine("------------------------------");
        telemetry.addData("Cycle", "%s%s  (#%d, %.1f s)", cycle, intakeSS.reversing ? " - REVERSE (X)" : "",
                cycleCount, stateTimer.seconds());
        telemetry.addData("Next", nextStepText());
        if (!lbNote.isEmpty()) telemetry.addLine(lbNote);
        telemetry.addData("Shooter On", shooterOn);
        telemetry.addData("Shooter Ready", shooterSS.isReadyToShoot());
        // ---- tuning: Dashboard "GlobalsTeleOp" SHOOTER_V1_* (one flywheel, same numbers to both motors) ----
        updateShotDip();
        telemetry.addData("Flywheel", "target %.0f | actual %.0f (avg) | error %.0f",
                shooterSS.target, shooterSS.velocity, shooterSS.target - shooterSS.velocity);
        telemetry.addData("  encoders 1 / 2", "%.0f (%s) / %.0f (%s)",
                shooterSS.v1, shooterSS.modeText1(), shooterSS.v2, shooterSS.modeText2());
        telemetry.addData("  kP / kI / kD / kF", "%.3f / %.3f / %.3f / %.2f", SHOOTER_V1_kP, SHOOTER_V1_kI, SHOOTER_V1_kD, SHOOTER_V1_kF);
        telemetry.addData("Shot dip 1 / 2 (lowest in last shot)", "%s / %s", dipText(dip1), dipText(dip2));
        telemetry.addLine();
        telemetry.addData("B1 / B2 / B3 / B4", "%s / %s / %s / %s", beamText(b1), beamText(b2), beamText(b3), beamText(b4));
        telemetry.addData("Intake / Feeder", "%s %.2f / %s %.2f",
                intakeSS.intake, intakeSS.intakePower, intakeSS.feeder, intakeSS.feederPower);
        telemetry.addData("Flap / Servo2", "%s / %s", shooterSS.flap, shooterSS.servo2);
        telemetry.addData("Drive", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("Heading", "%.1f", Math.toDegrees(Angle.normalizeSigned(follower.pose().heading())));
        Pose tp = follower.pose();
        telemetry.addLine(turretTest ? "------ Turret (TEST MODE - tracking paused) ------"
                : "------ Turret (GP2: dpad up track, right goal mode, down back, B start pose) ------");
        telemetry.addData("Alliance / tracking / goal mode", "%s / %s / %s (%s hive)", RobotHardware.getAlliance(),
                turretSS.tracking ? "ON" : "OFF", turretSS.goalMode, turretSS.activeHive);
        telemetry.addData("Goal / distance", "(%.1f, %.1f) / %.1f in", turretSS.goalX, turretSS.goalY, turretSS.distance);
        telemetry.addData("Wanted / commanded deg", "%.1f / %.1f%s", turretSS.wantedDeg, turretSS.commandedDeg,
                turretSS.atLimit ? "  AT LIMIT" : "");
        telemetry.addData("Turret servo", "%.3f%s", turretSS.servoPos, turretSS.badPose ? "  (bad pose ignored)" : "");
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg   (last reset: %s)", tp.x(), tp.y(), Math.toDegrees(tp.heading()), lastReset);
        addTurretTestTelemetry(tp);
        if (currentMonitor) {
            telemetry.addLine("------ Current (A) live / peak   (GP2 A = reset) ------");
            for (int i = 0; i < MOTOR_NAMES.length; i++) {
                telemetry.addData(MOTOR_NAMES[i], "%5.2f / %5.2f", motorAmps[i], motorPeakAmps[i]);
            }
            telemetry.addData("TOTAL", "%5.2f / %5.2f", totalAmps, totalPeakAmps);
        }
        telemetry.update();

        sendDashboardGraphs();
    }

    /** Lowest flywheel speed of each motor during the current / last SHOOTING step (smaller dip = better tune). */
    private void updateShotDip() {
        boolean shooting = cycle == Cycle.SHOOTING;
        if (shooting && !wasShooting) {
            dip1 = Double.MAX_VALUE;
            dip2 = Double.MAX_VALUE;
        }
        if (shooting) {
            dip1 = Math.min(dip1, shooterSS.v1);
            dip2 = Math.min(dip2, shooterSS.v2);
        }
        wasShooting = shooting;
    }

    private static String dipText(double dip) {
        return dip == Double.MAX_VALUE ? "-" : String.format("%.0f", dip);
    }

    /** Numbers for FTC Dashboard graphs (true / false sent as 1 / 0). */
    private void sendDashboardGraphs() {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("cycle state", cycle.ordinal());   // 0 IDLE 1 INTAKING 2 LOADING 3 FULL 4 SHOOTING 5 PURGE
        packet.put("flywheel target vel", shooterSS.target);
        packet.put("flywheel actual vel", shooterSS.velocity);   // average of both encoders
        packet.put("shooter1 actual vel", shooterSS.v1);
        packet.put("shooter2 actual vel", shooterSS.v2);
        packet.put("b1", b1 ? 1 : 0);
        packet.put("b2", b2 ? 1 : 0);
        packet.put("b3", b3 ? 1 : 0);
        packet.put("b4", b4 ? 1 : 0);
        packet.put("flap open", shooterSS.flap == ShooterSubsystem.FLAP.OPEN ? 1 : 0);
        packet.put("intake power", intakeSS.intakePower);
        packet.put("feeder power", intakeSS.feederPower);
        if (currentMonitor) {
            for (int i = 0; i < MOTOR_NAMES.length; i++) packet.put("current " + MOTOR_NAMES[i], motorAmps[i]);
            packet.put("current total", totalAmps);
        }
        packet.put("turret wanted deg", turretSS.wantedDeg);
        packet.put("turret commanded deg", turretSS.commandedDeg);
        packet.put("turret at limit", turretSS.atLimit ? 1 : 0);
        packet.put("pose x", follower.pose().x());
        packet.put("pose y", follower.pose().y());
        packet.put("pose heading deg", Math.toDegrees(follower.pose().heading()));
        packet.put("loop ms", loopMs);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    // =====================================================================================
    //                         SHOOT POSES + TURRET / SHOOTER TEST MODE
    // =====================================================================================

    private void shootPoseReset(Pose pose, String name, int which) {
        SafePose.set(hardwareMap, follower, pose);
        turretSS.poseWasReset();
        lastReset = name;
        shootPose = which;
    }

    // ---- the numbers TEST MODE works on: GlobalsAuto for a shoot pose, else TeleOp's own ----
    private double testTurret() {
        if (shootPose == 1) return GlobalsAuto.RED_UP_TURRET_SHOOT1;
        if (shootPose == 2) return GlobalsAuto.RED_UP_TURRET_SHOOT2;
        return testTurretPos;
    }

    private void setTestTurret(double pos) {
        pos = Range.clip(pos, GlobalsTeleOp.TURRET_SERVO_MIN, GlobalsTeleOp.TURRET_SERVO_MAX);
        if (shootPose == 1) GlobalsAuto.RED_UP_TURRET_SHOOT1 = pos;
        else if (shootPose == 2) GlobalsAuto.RED_UP_TURRET_SHOOT2 = pos;
        else testTurretPos = pos;
    }

    private double testVelocity() {
        if (shootPose == 1) return GlobalsAuto.RED_UP_SHOOTER_VEL_SHOOT_POSE_1;
        if (shootPose == 2) return GlobalsAuto.RED_UP_SHOOTER_VEL_SHOOT_POSE_2;
        return GlobalsTeleOp.SHOOTER_V1_VELOCITY;
    }

    private void setTestVelocity(double v) {
        v = Math.max(0, v);
        if (shootPose == 1) GlobalsAuto.RED_UP_SHOOTER_VEL_SHOOT_POSE_1 = v;
        else if (shootPose == 2) GlobalsAuto.RED_UP_SHOOTER_VEL_SHOOT_POSE_2 = v;
        else GlobalsTeleOp.SHOOTER_V1_VELOCITY = v;
    }

    private String testSource() {
        if (shootPose == 1) return "GlobalsAuto RED_UP_TURRET_SHOOT1 + RED_UP_SHOOTER_VEL_SHOOT_POSE_1 (shoot pose 1)";
        if (shootPose == 2) return "GlobalsAuto RED_UP_TURRET_SHOOT2 + RED_UP_SHOOTER_VEL_SHOOT_POSE_2 (shoot pose 2)";
        return "TeleOp values (press a shoot pose button to link GlobalsAuto)";
    }

    private void updateTurretTest() {
        if (currentGamepad2.y && !previousGamepad2.y) {
            turretTest = !turretTest;
            if (turretTest) {
                trackingBeforeTest = turretSS.tracking;
                turretSS.tracking = false;   // pause tracking
                testTurretPos = Double.isNaN(turretSS.servoPos) ? GlobalsTeleOp.TURRET_BACK : turretSS.servoPos;
                testSentPos = Double.NaN;
            } else {
                shooterSS.velocityOverride = Double.NaN;    // back to SHOOTER_V1_VELOCITY
                turretSS.setTracking(trackingBeforeTest);   // OFF -> turret to the back
            }
        }
        if (!turretTest) return;

        double pos = testTurret();
        if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) pos -= TURRET_STEP;
        if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) pos += TURRET_STEP;
        if (currentGamepad2.left_bumper && !previousGamepad2.left_bumper) pos -= TURRET_FINE_STEP;
        if (currentGamepad2.right_bumper && !previousGamepad2.right_bumper) pos += TURRET_FINE_STEP;
        if (currentGamepad2.x && !previousGamepad2.x) {
            Pose p = follower.pose();
            double[] goal = TurretSubsystem.hive(TurretSubsystem.nearestIsUp(p.x(), p.y()));
            pos = TurretSubsystem.aimServoPos(p, goal[0], goal[1]);
        }
        if (pos != testTurret()) setTestTurret(pos);

        double sendPos = testTurret();   // read every loop: Dashboard edits apply too
        if (sendPos != testSentPos) {
            robot.setTurret(sendPos);
            testSentPos = sendPos;
        }

        if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) setTestVelocity(testVelocity() + SHOOTER_STEP);
        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) setTestVelocity(testVelocity() - SHOOTER_STEP);
        shooterSS.velocityOverride = shootPose == 0 ? Double.NaN : testVelocity();
    }

    private void addTurretTestTelemetry(Pose pose) {
        if (!turretTest) {
            telemetry.addLine("GP2 Y = turret / shooter TEST MODE   GP2 L / R stick click = red up shoot pose 1 / 2");
            return;
        }
        String alliance = RobotHardware.isRed() ? "RED" : "BLUE";
        double servo = testTurret();
        telemetry.addLine("------ TEST MODE  GP2: dpad L/R turret 0.01, LB/RB 0.001, dpad U/D shooter 20, X aim ------");
        telemetry.addData("Using", testSource());
        telemetry.addData("Turret servo / angle", "%.3f / %.1f deg  (90 left, 180 back, 270 right)",
                servo, TurretSubsystem.posToDeg(servo));
        for (boolean up : new boolean[]{true, false}) {
            double[] g = TurretSubsystem.hive(up);
            telemetry.addData(alliance + (up ? " UP hive" : " DOWN hive"), "aim %.1f deg -> servo %.3f | %.1f in%s",
                    TurretSubsystem.aimDeg(pose, g[0], g[1]),
                    TurretSubsystem.aimServoPos(pose, g[0], g[1]),
                    TurretSubsystem.distanceToGoal(pose, g[0], g[1]),
                    TurretSubsystem.aimAtLimit(pose, g[0], g[1]) ? "  AT LIMIT (front dead zone)" : "");
        }
        telemetry.addData("Shooter target / actual", "%.0f / %.0f ticks/s", testVelocity(), shooterSS.velocity);
        telemetry.addData("Hood / adjust", "%.3f / %.3f", GlobalsTeleOp.HOOD_POS, GlobalsTeleOp.ADJUST_POS);
        telemetry.addData("FOR AUTO", "pose (%.2f, %.2f, %.1f deg)  turret %.3f (%.1f deg)  shooter %.0f",
                pose.x(), pose.y(), Math.toDegrees(Angle.normalizeSigned(pose.heading())),
                servo, TurretSubsystem.posToDeg(servo), testVelocity());
        if (shootPose != 0) telemetry.addLine("  (live in GlobalsAuto until restart - type final values into GlobalsAuto.java)");
    }

    @Override
    public void reset() {
        // OpMode stopped: everything off
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        super.reset();
    }

    // =====================================================================================
    //                                       CYCLE
    // =====================================================================================

    private void startCycle() {
        schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.CLOSE));
        cycleCount++;
        setCycle(Cycle.INTAKING);
    }

    private void toIdle() {
        schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.CLOSE));
        setCycle(Cycle.IDLE);
    }

    private void setCycle(Cycle next) {
        cycle = next;
        stateTimer.reset();
        lbNote = "";
    }

    private void updateBeamTimers() {
        boolean broken = b1 && b2 && b3 && b4;   // FULL needs all 4 beams (b4 added 2026-11-29)
        boolean clear = !b1 && !b2 && !b3 && !b4;  // shot ends when all 4 beams are clear
        if (broken && !allBrokenLast) allBrokenTimer.reset();
        if (clear && !allClearLast) allClearTimer.reset();
        allBrokenLast = broken;
        allClearLast = clear;
    }

    private void updateCycle() {
        if (intakeSS.reversing) return;   // X held: the cycle waits

        switch (cycle) {
            case INTAKING:
                if (b2) {
                    shooterOn = true;            // first cycle: shooter starts here, then stays on
                                                 // (intake + feeder keep running until all 4 beams)
                    setCycle(Cycle.LOADING);
                }
                break;

            case LOADING:
                if (allBrokenLast && allBrokenTimer.seconds() >= ALL_BROKEN_S) {
                    setCycle(Cycle.FULL);
                }
                break;

            case SHOOTING: {
                boolean feeding = stateTimer.seconds() >= FEED_DELAY_S;
                boolean empty = feeding && allClearLast && allClearTimer.seconds() >= CLEAR_S;
                boolean timeout = stateTimer.seconds() >= SHOT_MAX_S;
                if (empty || timeout) {
                    if (AUTO_NEXT_CYCLE) {
                        startCycle();
                    } else {
                        toIdle();
                    }
                }
                break;
            }

            default:
                break;
        }
    }

    /** Works out what intake + feeder should do now and schedules the commands only when it changes. */
    private void applyIntakeFeeder() {
        IntakeSubsystem.INTAKE wantIntake;
        IntakeSubsystem.FEEDER wantFeeder;

        switch (cycle) {
            case INTAKING:
                wantIntake = IntakeSubsystem.INTAKE.ON;
                wantFeeder = IntakeSubsystem.FEEDER.ON;
                break;
            case LOADING:   // feeder stops while b2 + b3 are broken, intake keeps running until all 4 (FULL)
                wantIntake = IntakeSubsystem.INTAKE.ON;
                wantFeeder = (b2 && b3) ? IntakeSubsystem.FEEDER.OFF : IntakeSubsystem.FEEDER.ON;
                break;
            case SHOOTING:
                boolean feeding = stateTimer.seconds() >= FEED_DELAY_S;
                wantIntake = feeding ? IntakeSubsystem.INTAKE.SLOW : IntakeSubsystem.INTAKE.OFF;
                wantFeeder = feeding ? IntakeSubsystem.FEEDER.SLOW : IntakeSubsystem.FEEDER.OFF;
                break;
            case PURGE:
                wantIntake = IntakeSubsystem.INTAKE.PURGE;
                wantFeeder = IntakeSubsystem.FEEDER.PURGE;
                break;
            default:   // IDLE, FULL
                wantIntake = IntakeSubsystem.INTAKE.OFF;
                wantFeeder = IntakeSubsystem.FEEDER.OFF;
                break;
        }
        // (X held: IntakeSubsystem.periodic() reverses both motors over these states)

        if (wantIntake != lastAppliedIntake || wantFeeder != lastAppliedFeeder) {
            schedule(new ParallelCommandGroup(
                    intakeSS.INTAKECommand(wantIntake),
                    intakeSS.FEEDERCommand(wantFeeder)
            ));
            lastAppliedIntake = wantIntake;
            lastAppliedFeeder = wantFeeder;
        }
    }

    private String nextStepText() {
        switch (cycle) {
            case IDLE:     return "RB = start intaking";
            case INTAKING: return "waiting for b2";
            case LOADING:  return "waiting for b1 + b2 + b3 + b4";
            case FULL:     return shooterOn ? "LB = shoot" : "press B (shooter), then LB";
            case SHOOTING: return stateTimer.seconds() < FEED_DELAY_S ? "flap opening" : "feeding - waiting for all beams clear";
            case PURGE:    return "dpad left = stop";
            default:       return "";
        }
    }

    // =====================================================================================
    //                                      HELPERS
    // =====================================================================================

    public void resetYaw() {
        Pose p = follower.pose();
        SafePose.set(hardwareMap, follower, new Pose(p.x(), p.y(), 0));
    }

    private static double deadzone(double value) {
        return Math.abs(value) < 0.05 ? 0 : value;
    }

    private static String beamText(boolean broken) {
        return broken ? "BROKEN" : "clear";
    }

    private void readMotorCurrents() {
        if (!currentMonitor) return;
        if (currentTimer.milliseconds() < CURRENT_READ_MS) return;
        currentTimer.reset();
        totalAmps = 0;
        for (int i = 0; i < currentMotors.length; i++) {
            motorAmps[i] = currentMotors[i].getCurrent(CurrentUnit.AMPS);
            motorPeakAmps[i] = Math.max(motorPeakAmps[i], motorAmps[i]);
            totalAmps += motorAmps[i];
        }
        totalPeakAmps = Math.max(totalPeakAmps, totalAmps);
    }

    private void resetPeakCurrents() {
        for (int i = 0; i < motorPeakAmps.length; i++) motorPeakAmps[i] = 0;
        totalPeakAmps = 0;
    }
}
