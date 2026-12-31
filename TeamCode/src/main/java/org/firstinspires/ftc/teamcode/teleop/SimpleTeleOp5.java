package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.hardware.SafePose;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.ALL_BROKEN_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.AUTO_NEXT_CYCLE;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.CLEAR_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.HOOD_POS;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_VELOCITY;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kD;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kF;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kI;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOOTER_V1_kP;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOT_MAX_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.STRAFE_SPEED;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.TURN_SPEED;
import static org.firstinspires.ftc.teamcode.tele_sequences.InitSequence.initSequence;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTurret.*;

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
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem5;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTurret;
import org.firstinspires.ftc.teamcode.sujal.RobotLogger;
import org.firstinspires.ftc.teamcode.util.PoseStore;

import java.util.Locale;

/*
 * ========================= SIMPLE TELEOP 5 (CYCLES + TURRET V5) =========================
 *
 * = "Simple TeleOp 3 (Cycles + Turret Tracking)" (= TeleOp 1 cycle + odometry turret) with everything for the turret
 *   this robot can do (numbers: Dashboard "GlobalsTurret", T5_*; TeleOp 1 / 3 / 4 + autos are NOT changed):
 *   - own measured servo map + pivot (TurretCalibration fills them in)
 *   - driver NUDGE (GP2 dpad left / right) + a saved TRIM per hive (GP2 X)
 *   - shooter SPEED + HOOD from the hive distance (table, T5_USE_SPEED_TABLE / T5_USE_HOOD_TABLE), held during a shot
 *   - TUNE MODE (T5_TUNE_MODE) to fill that table: GP2 sticks change speed / hood, A / LB / RB mark HIT / SHORT / LONG
 *   - LB shoots only when the flywheel is at speed (T5_READY_GATE, within T5_READY_TOL)
 *   - battery compensation fixed at START (same as the V5 autos)
 *   - BACK no longer leaves the turret pointing wrong (TeleOp 3 bug)
 *   - RUN LOG: /sdcard/FIRST/robotlogs/teleop5_<date_time>.csv (T5_LOG_HZ rows/s, every loop while shooting)
 *     -> laptop: tools/get_logs.ps1 (Downloads\ROBOT_LOGS)
 *
 * THE CYCLE (same as TeleOp 1 / 3)
 *   INTAKING (RB) -> b2 -> LOADING (shooter ON) -> all 4 beams ALL_BROKEN_S -> FULL
 *   LB (shooter ON + at speed) -> SHOOTING: flap OPEN, after FEED_DELAY_S intake + feeder SLOW
 *   all 4 beams clear CLEAR_S (or SHOT_MAX_S) -> INTAKING again (AUTO_NEXT_CYCLE) or IDLE
 *
 * ---------------------------------- INIT (gamepad 1) ----------------------------------
 *   BACK init sequence | X field / robot centric | Y current monitor | RB / LB alliance RED / BLUE
 *
 * ---------------------------------- GAMEPAD 1 ----------------------------------
 *   Left stick drive, right stick x turn
 *   RB  start / stop a cycle        LB  shoot (shooter ON + at speed) / stop the shot
 *   B   shooter ON / OFF            X hold  eject (reverse, flap OPEN)
 *   A   turret tracking ON / OFF    BACK  everything OFF (turret keeps tracking if it was)
 *   Dpad left stop | Dpad right purge | Dpad up / down servo2 close / open
 *   Right / left stick click  pose reset: corner 1 / corner 2 (push the robot into that corner first)
 *
 * ---------------------------------- GAMEPAD 2 (turret) ----------------------------------
 *   Dpad up     tracking ON / OFF            Dpad down  tracking OFF, turret back
 *   Dpad left   nudge LEFT  (+T5_NUDGE_STEP_DEG)   Dpad right  nudge RIGHT
 *   Y           nudge back to 0              X   save the nudge into this hive's trim (copy it into the code later!)
 *   Left stick click  goal mode AUTO -> FORCE_UP -> FORCE_DOWN
 *   B           pose reset: alliance START pose
 *   A           (normal) reset peak currents (current monitor ON)
 *   TUNE MODE (T5_TUNE_MODE = true at START):
 *     right stick up / down  speed +/- T5_TUNE_VEL_STEP      left stick up / down  hood +/- T5_TUNE_HOOD_STEP
 *     A = last shot HIT      LB = SHORT      RB = LONG   (each one = a log line with distance, speed, hood, aim, battery)
 */
@TeleOp(name = "Simple TeleOp 5 (Turret V5)", group = "simple1")
public class SimpleTeleOp5 extends CommandOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();

    IntakeSubsystem intakeSS;
    ShooterSubsystem1 shooterSS;

    public Follower follower;

    private Gamepad currentGamepad1;
    private Gamepad currentGamepad2;
    private Gamepad previousGamepad1;
    private Gamepad previousGamepad2;

    TurretSubsystem5 turretSS;
    private String lastReset = "-";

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

    // ---------------- TeleOp 5: shot settings ----------------
    private boolean tuneMode = false;                 // T5_TUNE_MODE at START
    private double tuneVel = Double.NaN, tuneHood = Double.NaN;
    private double hoodSent = Double.NaN;             // last hood position sent
    private int hoodResendLoops = 0;                  // init sequence sets HOOD_POS a loop later: send ours again
    private double velSent = Double.NaN;              // last table / tune speed sent (velocityOverride)
    private String shotNote = "";                     // last HIT / SHORT / LONG / trim note
    private int hits = 0, shorts = 0, longs = 0;
    private int shotCount = 0;
    private double lastShotDist = Double.NaN, lastShotVel = Double.NaN, lastShotHood = Double.NaN;
    private double lastShotAim = Double.NaN, lastShotBatt = Double.NaN, lastShotSpeed = Double.NaN;
    private boolean rsUpLast = false, rsDownLast = false, lsUpLast = false, lsDownLast = false;

    // ---------------- TeleOp 5: battery compensation (fixed at START) ----------------
    private final double[] battSamples = new double[10];
    private int battCount = 0, battNext = 0;
    private double lastBattSample = Double.NaN, startBattery = Double.NaN;

    // ---------------- TeleOp 5: run log ----------------
    private RobotLogger log;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();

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
        turretSS = new TurretSubsystem5(robot);     // odometry turret tracking (GlobalsTurret)

        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            currentMotors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
        }

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, startPoseText());   // final start pose is set again at START (alliance may change)
        follower.update();
        if (T5_LOG) startLog();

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

            sampleInitBattery();
            telemetry.addLine("Simple TeleOp 5 (Turret V5) - POLLEN only");
            telemetry.addData("Alliance (RB red / LB blue)", RobotHardware.getAlliance());
            Pose sp = startPoseText();
            telemetry.addData("Start pose", "%s  x %.1f  y %.1f  h %.0f deg", startSource(), sp.x(), sp.y(), Math.toDegrees(sp.heading()));
            telemetry.addData("Init sequence (BACK)", initDone ? "Initialized" : "not yet (runs at START)");
            telemetry.addData("Drive (X)", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
            telemetry.addData("Current monitor (Y)", currentMonitor ? "ON" : "OFF");
            telemetry.addData("Tracking at START / tune mode", "%s / %s", T5_TRACK_AT_START ? "ON" : "OFF", T5_TUNE_MODE ? "ON" : "OFF");
            telemetry.addData("Speed / hood table", "%s / %s", T5_USE_SPEED_TABLE ? "ON" : "OFF", T5_USE_HOOD_TABLE ? "ON" : "OFF");
            telemetry.addData("Batt comp", "%s | INIT battery %.2f V -> kF at START %.3f", T5_BATT_COMP ? "ON" : "OFF", initBattery(), compKf());
            telemetry.addData("Log", log == null ? "OFF (T5_LOG)" : log.status());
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

        // battery compensation: kF worked out ONCE from the INIT battery, fixed for the whole TeleOp
        startBattery = initBattery();
        shooterSS.kFOverride = T5_BATT_COMP ? compKf() : Double.NaN;
        tuneMode = T5_TUNE_MODE;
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
            turretSS.setTracking(T5_TRACK_AT_START);
            hoodResendLoops = 5;
            matchTimer.reset();
            logStart();
        }

        robot.clearBulkCache();
        CommandScheduler.getInstance().run();   // subsystem periodic(): flywheel PIDF, intake / feeder powers

        // (hood: updateShotSettings() below; adjust: init sequence)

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
            event("POSE RESET alliance start pose");
        }

        // ---------------- Turret buttons (gamepad 2, + gamepad 1 A for tracking) ----------------
        if ((currentGamepad2.dpad_up && !previousGamepad2.dpad_up)
                || (currentGamepad1.a && !previousGamepad1.a)) {
            turretSS.setTracking(!turretSS.tracking);
        }
        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
            turretSS.toBack();
        }
        if (currentGamepad2.left_stick_button && !previousGamepad2.left_stick_button) {
            turretSS.cycleGoalMode();
        }
        if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
            turretSS.nudgeDeg += T5_NUDGE_STEP_DEG;
        }
        if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
            turretSS.nudgeDeg -= T5_NUDGE_STEP_DEG;
        }
        if (currentGamepad2.y && !previousGamepad2.y) {
            turretSS.nudgeDeg = 0;
        }
        if (currentGamepad2.x && !previousGamepad2.x) {
            String hiveName = RobotHardware.getAlliance() + " " + turretSS.activeHive;
            double nudge = turretSS.nudgeDeg;
            if (turretSS.saveNudgeToHive()) {
                shotNote = String.format(Locale.US, "SAVED %s trim %+.1f deg (was nudge %+.1f) - copy it into GlobalsTurret!",
                        hiveName, turretSS.hiveTrim(), nudge);
            } else {
                shotNote = "Trim NOT saved (tracking OFF or T5_USE_HIVE_TRIM false)";
            }
            event(shotNote);
        }

        // ---------------- Tune mode: speed / hood (GP2 sticks), shot marks (GP2 A / LB / RB) ----------------
        if (tuneMode) tuneButtons();

        // ---------------- Everything off ----------------
        if (currentGamepad1.back && !previousGamepad1.back) {
            shooterOn = false;
            intakeSS.reversing = false;
            schedule(initSequence(intakeSS, shooterSS));
            setCycle(Cycle.IDLE);
            lastAppliedIntake = IntakeSubsystem.INTAKE.OFF;   // init sequence already set these
            lastAppliedFeeder = IntakeSubsystem.FEEDER.OFF;
            lastAppliedShooterOn = false;
            // the init sequence puts the turret at TURRET_V1_POS: TurretSubsystem5 sees that and aims again by itself
            hoodResendLoops = 5;                 // ... and the hood at HOOD_POS: send ours again (next loops)
            velSent = Double.NaN;
            event("BACK (init sequence)");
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
            } else if (T5_READY_GATE && !shooterSS.isReadyToShoot(T5_READY_TOL)) {
                lbNote = String.format(Locale.US, "LB ignored - not at speed (error %.0f > %.0f)",
                        shooterSS.target - shooterSS.velocity, T5_READY_TOL);
                event(lbNote);
            } else {
                schedule(shooterSS.FLAPCommand(ShooterSubsystem.FLAP.OPEN));
                setCycle(Cycle.SHOOTING);
                rememberShot();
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
        if (!tuneMode && currentMonitor && currentGamepad2.a && !previousGamepad2.a) {
            resetPeakCurrents();
        }

        // ---------------- Cycle (beams) ----------------
        updateBeamTimers();
        updateCycle();

        // ---------------- TeleOp 5: speed + hood (table / tune), held during a shot ----------------
        updateShotSettings();

        // ---------------- Apply shooter only on change ----------------
        if (shooterOn != lastAppliedShooterOn) {
            schedule(shooterSS.SHOOTERCommand(shooterOn ? ShooterSubsystem.SHOOTER.ON : ShooterSubsystem.SHOOTER.OFF));
            lastAppliedShooterOn = shooterOn;
        }

        // ---------------- Apply intake / feeder only on change ----------------
        applyIntakeFeeder();

        readMotorCurrents();
        logRow();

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
        telemetry.addLine("------ Turret V5 (GP2: dpad up track | down back | left/right nudge | Y nudge 0 | X save trim | LS goal) ------");
        telemetry.addData("Alliance / tracking / goal mode", "%s / %s / %s (%s hive)", RobotHardware.getAlliance(),
                turretSS.tracking ? "ON" : "OFF", turretSS.goalMode, turretSS.activeHive);
        telemetry.addData("Goal / distance", "(%.1f, %.1f) / %.1f in", turretSS.goalX, turretSS.goalY, turretSS.distance);
        telemetry.addData("Wanted / commanded deg", "%.1f / %.1f%s", turretSS.wantedDeg, turretSS.commandedDeg,
                turretSS.atLimit ? "  AT LIMIT" : "");
        telemetry.addData("Turret servo", "%.3f%s", turretSS.servoPos, turretSS.badPose ? "  (bad pose ignored)" : "");
        telemetry.addData("Nudge / hive trim / all trim", "%+.1f / %+.1f / %+.1f deg", turretSS.nudgeDeg, turretSS.hiveTrim(), T5_TRIM_DEG);
        telemetry.addData("Shot speed / hood", "%.0f / %.3f   (%s)", shooterSS.target, hoodSent, shotSource());
        telemetry.addData("Batt comp", "%s  INIT %.2f V  kF %.3f", T5_BATT_COMP ? "ON" : "OFF", startBattery, shooterSS.kFUsed);
        if (tuneMode) {
            telemetry.addLine("------ TUNE MODE (GP2 RS up/down speed, LS up/down hood | A HIT, LB SHORT, RB LONG) ------");
            telemetry.addData("Tune speed / hood", "%.0f / %.3f   at %.1f in", tuneVel, tuneHood, turretSS.distanceFiltered);
            telemetry.addData("Marks HIT / SHORT / LONG", "%d / %d / %d", hits, shorts, longs);
        }
        if (!shotNote.isEmpty()) telemetry.addLine(shotNote);
        telemetry.addData("Log", log == null ? "OFF" : log.status());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg   (last reset: %s)", tp.x(), tp.y(), Math.toDegrees(tp.heading()), lastReset);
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

    @Override
    public void reset() {
        // OpMode stopped: everything off
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        if (log != null) {
            event("STOP");
            log.close();                          // the writer thread finishes the file by itself
        }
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
    //                         TELEOP 5: SPEED / HOOD, TUNE MODE, BATTERY, LOG
    // =====================================================================================

    /** Speed + hood: tune values, else table, else the TeleOp 1 values. Not changed during a shot. */
    private void updateShotSettings() {
        double dist = turretSS.distanceFiltered;
        boolean distOk = !turretSS.badPose && !Double.isNaN(dist);
        if (cycle == Cycle.SHOOTING) return;              // speed + hood held while the balls go out
        if (hoodResendLoops > 0) {
            hoodResendLoops--;
            hoodSent = Double.NaN;
        }

        // ---- speed ----
        double vel;
        if (tuneMode) {
            if (Double.isNaN(tuneVel)) tuneVel = T5_USE_SPEED_TABLE && distOk ? TurretSubsystem5.tableVelocity(dist) : SHOOTER_V1_VELOCITY;
            vel = tuneVel;
        } else if (T5_USE_SPEED_TABLE && distOk) {
            vel = TurretSubsystem5.tableVelocity(dist);
        } else {
            vel = Double.NaN;                             // ShooterSubsystem1 uses SHOOTER_V1_VELOCITY
        }
        if (Double.isNaN(vel)) {
            if (!Double.isNaN(shooterSS.velocityOverride)) shooterSS.velocityOverride = Double.NaN;
            velSent = Double.NaN;
        } else if (Double.isNaN(velSent) || Math.abs(vel - velSent) > T5_VEL_WRITE_TOL || (tuneMode && vel != velSent)) {
            shooterSS.velocityOverride = vel;
            velSent = vel;
        }

        // ---- hood ----
        double hood;
        if (tuneMode) {
            if (Double.isNaN(tuneHood)) tuneHood = T5_USE_HOOD_TABLE && distOk ? TurretSubsystem5.tableHood(dist) : HOOD_POS;
            hood = tuneHood;
        } else if (T5_USE_HOOD_TABLE && distOk) {
            hood = TurretSubsystem5.tableHood(dist);
        } else {
            hood = HOOD_POS;
        }
        hood = Range.clip(hood, 0, 1);
        if (Double.isNaN(hoodSent) || Math.abs(hood - hoodSent) > T5_HOOD_WRITE_TOL || (tuneMode && hood != hoodSent)) {
            robot.setHood(hood);
            hoodSent = hood;
        }
    }

    private String shotSource() {
        if (tuneMode) return "TUNE";
        String v = T5_USE_SPEED_TABLE ? "speed table" : "speed fixed";
        String h = T5_USE_HOOD_TABLE ? "hood table" : "hood fixed";
        return v + ", " + h;
    }

    /** GP2 in tune mode: sticks change speed / hood (one step per push), A / LB / RB mark the last shot. */
    private void tuneButtons() {
        boolean rsUp = currentGamepad2.right_stick_y < -0.6, rsDown = currentGamepad2.right_stick_y > 0.6;
        boolean lsUp = currentGamepad2.left_stick_y < -0.6, lsDown = currentGamepad2.left_stick_y > 0.6;
        if (!Double.isNaN(tuneVel)) {
            if (rsUp && !rsUpLast) tuneVel += T5_TUNE_VEL_STEP;
            if (rsDown && !rsDownLast) tuneVel = Math.max(0, tuneVel - T5_TUNE_VEL_STEP);
        }
        if (!Double.isNaN(tuneHood)) {
            if (lsUp && !lsUpLast) tuneHood = Range.clip(tuneHood + T5_TUNE_HOOD_STEP, 0, 1);
            if (lsDown && !lsDownLast) tuneHood = Range.clip(tuneHood - T5_TUNE_HOOD_STEP, 0, 1);
        }
        rsUpLast = rsUp; rsDownLast = rsDown; lsUpLast = lsUp; lsDownLast = lsDown;

        if (currentGamepad2.a && !previousGamepad2.a) markShot("HIT");
        if (currentGamepad2.left_bumper && !previousGamepad2.left_bumper) markShot("SHORT");
        if (currentGamepad2.right_bumper && !previousGamepad2.right_bumper) markShot("LONG");
    }

    /** Values at the moment LB started the shot (the marks refer to these). */
    private void rememberShot() {
        shotCount++;
        lastShotDist = turretSS.distanceFiltered;
        lastShotVel = shooterSS.target;
        lastShotHood = hoodSent;
        lastShotAim = turretSS.commandedDeg;
        lastShotBatt = shooterSS.voltage;
        lastShotSpeed = robotSpeed();
        Pose p = follower.pose();
        event(String.format(Locale.US,
                "SHOT %d dist=%.1f target=%.0f actual=%.0f hood=%.3f aim=%.1f nudge=%+.1f trim=%+.1f x=%.1f y=%.1f h=%.1f batt=%.2f robot_speed=%.1f hive=%s %s%s",
                shotCount, lastShotDist, shooterSS.target, shooterSS.velocity, hoodSent, turretSS.commandedDeg,
                turretSS.nudgeDeg, turretSS.hiveTrim(), p.x(), p.y(), Math.toDegrees(p.heading()), shooterSS.voltage,
                lastShotSpeed, turretSS.activeHive, turretSS.tracking ? "tracking" : "NOT tracking",
                turretSS.atLimit ? " AT_LIMIT" : ""));
    }

    private void markShot(String what) {
        if (what.equals("HIT")) hits++;
        else if (what.equals("SHORT")) shorts++;
        else longs++;
        shotNote = String.format(Locale.US, "Shot %d marked %s  (dist %.1f in, speed %.0f, hood %.3f)",
                shotCount, what, lastShotDist, lastShotVel, lastShotHood);
        event(String.format(Locale.US, "MARK %s shot=%d dist=%.1f target=%.0f hood=%.3f aim=%.1f batt=%.2f robot_speed=%.1f",
                what, shotCount, lastShotDist, lastShotVel, lastShotHood, lastShotAim, lastShotBatt, lastShotSpeed));
    }

    private double robotSpeed() {
        com.pedropathing.math.Velocity v = follower.velocity();
        return v == null ? Double.NaN : Math.hypot(v.vx, v.vy);
    }

    // ---- battery compensation (same as the V5 autos) ----

    private void sampleInitBattery() {
        double v = shooterSS.voltage;
        if (v <= 0 || v == lastBattSample) return;        // only new readings (it is read every 100 ms)
        lastBattSample = v;
        battSamples[battNext] = v;
        battNext = (battNext + 1) % battSamples.length;
        if (battCount < battSamples.length) battCount++;
    }

    private double initBattery() {
        if (battCount == 0) return shooterSS.voltage;
        double sum = 0;
        for (int i = 0; i < battCount; i++) sum += battSamples[i];
        return sum / battCount;
    }

    private double compKf() {
        double v = initBattery();
        if (v < 8) return SHOOTER_V1_kF;                   // no sensible reading: no compensation
        return SHOOTER_V1_kF * Range.clip(T5_COMP_REF_V / v, 1 - T5_COMP_MAX, 1 + T5_COMP_MAX);
    }

    // ---- run log ----

    private void startLog() {
        log = new RobotLogger("teleop5",
                RobotLogger.num("t_s", 2),
                RobotLogger.num("loop_ms", 1),
                RobotLogger.text("cycle", true),
                RobotLogger.num("x", 1), RobotLogger.num("y", 1), RobotLogger.num("h_deg", 1),
                RobotLogger.num("robot_speed", 1),
                RobotLogger.flag("tracking", true),
                RobotLogger.text("goal_mode", true),
                RobotLogger.text("hive", true),
                RobotLogger.num("dist", 1), RobotLogger.num("dist_f", 1),
                RobotLogger.num("want_deg", 1), RobotLogger.num("cmd_deg", 1),
                RobotLogger.num("servo", 3),
                RobotLogger.flag("at_limit", true), RobotLogger.flag("bad_pose", true),
                RobotLogger.num("nudge", 1), RobotLogger.num("hive_trim", 1),
                RobotLogger.flag("shooter_on", true),
                RobotLogger.num("sh_target", 0), RobotLogger.num("sh_vel", 0),
                RobotLogger.num("v1", 0), RobotLogger.num("v2", 0),
                RobotLogger.num("hood", 3),
                RobotLogger.flag("ready", false),
                RobotLogger.text("flap", true),
                RobotLogger.flag("b1", false), RobotLogger.flag("b2", false),
                RobotLogger.flag("b3", false), RobotLogger.flag("b4", false),
                RobotLogger.num("intake", 2), RobotLogger.num("feeder", 2),
                RobotLogger.num("batt_v", 2),
                RobotLogger.num("kf_used", 3),
                RobotLogger.flag("tune", true));
        log.settings(GlobalsTurret.class);
        log.settings(GlobalsTeleOp.class);
    }

    private void logStart() {
        if (log == null) return;
        log.start();
        event(String.format(Locale.US, "used: alliance=%s start=%s batt_init=%.2f kF=%s (comp %s, ref %.2f, max %.2f) tune=%s speed_table=%s hood_table=%s ready_gate=%s tol=%.0f",
                RobotHardware.getAlliance(), lastReset, startBattery,
                Double.isNaN(shooterSS.kFOverride) ? "base " + SHOOTER_V1_kF : String.format(Locale.US, "%.3f", shooterSS.kFOverride),
                T5_BATT_COMP ? "ON" : "OFF", T5_COMP_REF_V, T5_COMP_MAX, tuneMode, T5_USE_SPEED_TABLE, T5_USE_HOOD_TABLE,
                T5_READY_GATE, T5_READY_TOL));
        logTimer.reset();
    }

    private void event(String text) {
        if (log != null) log.event(text);
    }

    /** One row every 1 / T5_LOG_HZ s, every loop while SHOOTING. */
    private void logRow() {
        if (log == null) return;
        boolean due = cycle == Cycle.SHOOTING || logTimer.seconds() >= 1.0 / Math.max(1, T5_LOG_HZ);
        if (!due) return;
        logTimer.reset();
        Pose p = follower.pose();
        log.row();
        log.add(matchTimer.seconds());
        log.add(loopMs);
        log.add(cycle);
        log.add(p.x()); log.add(p.y()); log.add(Math.toDegrees(p.heading()));
        log.add(robotSpeed());
        log.add(turretSS.tracking);
        log.add(turretSS.goalMode);
        log.add(turretSS.activeHive);
        log.add(turretSS.distance); log.add(turretSS.distanceFiltered);
        log.add(turretSS.wantedDeg); log.add(turretSS.commandedDeg);
        log.add(turretSS.servoPos);
        log.add(turretSS.atLimit); log.add(turretSS.badPose);
        log.add(turretSS.nudgeDeg); log.add(turretSS.hiveTrim());
        log.add(shooterOn);
        log.add(shooterSS.target); log.add(shooterSS.velocity);
        log.add(shooterSS.v1); log.add(shooterSS.v2);
        log.add(hoodSent);
        log.add(shooterSS.isReadyToShoot(T5_READY_TOL));
        log.add(shooterSS.flap);
        log.add(b1); log.add(b2); log.add(b3); log.add(b4);
        log.add(intakeSS.intakePower); log.add(intakeSS.feederPower);
        log.add(shooterSS.voltage);
        log.add(shooterSS.kFUsed);
        log.add(tuneMode);
        log.commit();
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
