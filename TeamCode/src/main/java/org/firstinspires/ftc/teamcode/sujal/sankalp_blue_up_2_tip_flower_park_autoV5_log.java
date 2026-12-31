package org.firstinspires.ftc.teamcode.sujal;

import org.firstinspires.ftc.teamcode.hardware.SafePose;

import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.flapClose;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.servo2Down;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.servo2Up;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.shootAll;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.waitForSpeed;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.speedThenShoot;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.spinUp;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.stopAll;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.stopAllKeepServo2;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.turret;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;
import static org.firstinspires.ftc.teamcode.tele_sequences.InitSequence.initSequence;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.autopaths.bluepaths.sankalp_blue_up_2_tip_flower_park_v4;
import org.firstinspires.ftc.teamcode.commands.AtPathFraction;
import org.firstinspires.ftc.teamcode.commands.IntakeUntilFullCommand;
import org.firstinspires.ftc.teamcode.commands.NudgeCommand;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.commands.SettleCommand;
import org.firstinspires.ftc.teamcode.commands.TurnCommand;
import org.firstinspires.ftc.teamcode.hardware.GlobalsAuto;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.imu.NavxIMU;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.util.PoseStore;

import java.util.Locale;

/*
 * BLUE UP - 2 tip + FLOWER + park, V5 LOG (sujal) = Blue V4 LOG EXACTLY (same paths, same BLUE_UP_V4_* numbers, same
 * feeding / tolerances) + flywheel BATTERY COMPENSATION (GlobalsAuto BLUE_UP_V5_*, ShooterSubsystem1 kFOverride):
 * kF = SHOOTER_V1_kF x BLUE_UP_V5_COMP_REF_V / INIT battery, worked out ONCE at START, fixed for the whole auto.
 * BLUE_UP_V5_BATT_COMP = false -> behaves exactly like Blue V4. Log: blue_up_2_tip_flower_v5_*.csv, extra columns
 * batt_init (INIT battery used) + kf_used (kF sent to the hub), and an E line when kF is sent.
 *
 * Original Blue V4 notes: BLUE UP - 2 tip + FLOWER + park, V4 LOG (sujal) = the red V4 LOG, field turned 180 deg (bluepaths file), own BLUE_UP_V4_* values.
 * RED UP original: V3 LOG auto (2026-12-26) with the flower added:
 *   1 preload shot at START -> 2 garden + intake + nudge -> 3 blue, stop at MID, turn CW, green, stop at SHOOT
 *   -> 4 shot 2 -> 5 SHOOT -> FLOWER (flower deploy DOWN = servo2 OPEN, turret to BLUE_UP_V4_TURRET_FLOWER, intake)
 *   -> 6 SHOT 3 FROM THE FLOWER (where the robot stopped, flower deploy still DOWN, wait) -> 7 park from the flower.
 *   Steps 5-6 only if shot 2 is done before BLUE_UP_V4_FLOWER_LATEST_S (else straight from SHOOT to park, logged).
 * Paths: autopaths/bluepaths/sankalp_blue_up_2_tip_flower_park_v4. Numbers: GlobalsAuto BLUE_UP_V4_* + AUTO_*.
 *
 * RUN LOG -> Control Hub /sdcard/FIRST/robotlogs/blue_up_2_tip_flower_v5_<date_time>.csv  (sujal/RobotLogger, own thread)
 *   INIT: every GlobalsAuto + GlobalsTeleOp value, the whole Pedro config, the path poses; a sample every INIT_LOG_MS.
 *   RUN, EVERY loop (not the STOP loop: the hubs read junk then): pose, speed, follower target + error, Foresight,
 *         drive powers, raw pods + navX, beams, intake / feeder, flap, servo2, turret, shooter.
 *   E lines: every change + each leg START / END (yellow, nudge, blue, settle-mid, turn, green, settle-shoot,
 *         to-flower, park), intake results, the flower skip decision.
 */
@Autonomous(name = "Blue Up 2 Tip Flower Park V5 LOG (batt comp)", group = "Blue", preselectTeleOp = "Simple TeleOp 1 (Cycles, hub PIDF)")
public class sankalp_blue_up_2_tip_flower_park_autoV5_log extends LinearOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    private IntakeSubsystem intakeSS;
    private ShooterSubsystem1 shooterSS;
    public Follower follower;

    private String step = "INIT";   // shown on telemetry, so you can see where the auto is

    // ---- run log ----
    private static final double INIT_LOG_MS = 100;   // INIT: one sample this often (RUN: every loop)
    private RobotLogger log;
    private PedroProbe probe;
    private Foresight foresight;
    private final ElapsedTime matchTimer = new ElapsedTime();   // seconds since START
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime initLogTimer = new ElapsedTime();
    private final ElapsedTime legTimer = new ElapsedTime();
    private double loopMs = 0;
    private String leg = "-";
    private Pose legStartPose;
    private IntakeUntilFullCommand gardenIntake;
    private IntakeUntilFullCommand flowerIntake;

    @Override
    public void runOpMode() {

        // ==================== SETUP (runs once when INIT is pressed) ====================
        CommandScheduler.getInstance().reset();

        robot.init(hardwareMap);                                   // bulk caching MANUAL -> clearBulkCache() every loop
        RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);     // TeleOp + turret hive choice use this
        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem1(robot);
        shooterSS.velocityOverride = BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_1;         // this auto's shooter speed (TeleOp keeps its own)

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, sankalp_blue_up_2_tip_flower_park_v4.START);         // robot must be placed exactly here
        follower.update();
        probe = new PedroProbe(follower);
        foresight = probe.foresight();
        startLog();

        // init positions: shooter OFF, flap + servo2 CLOSED, hood HOOD_POS, intake OFF ... then turret at shoot pose 1
        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, BLUE_UP_V4_TURRET_SHOOT1)
        ));

        // ==================== INIT LOOP (until START is pressed) ====================
        while (opModeInInit()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            robot.clearBulkCache();                  // fresh sensor readings this loop
            CommandScheduler.getInstance().run();    // runs the init commands above + subsystem periodic()
            follower.update();
            if (initLogTimer.milliseconds() >= INIT_LOG_MS) {
                initLogTimer.reset();
                logRow("INIT");
            }
            sampleInitBattery();                     // V5: resting battery (last 1 s of INIT) for the compensation

            telemetry.addLine("BLUE UP 2 TIP FLOWER PARK V5 LOG (batt comp) - robot at START (100.75, 132.75) facing UP (90)");
            telemetry.addData("Turret shoot 1 / 2 / flower", "%.3f / %.3f / %.3f", BLUE_UP_V4_TURRET_SHOOT1, BLUE_UP_V4_TURRET_SHOOT2, BLUE_UP_V4_TURRET_FLOWER);
            telemetry.addData("Hood shots 1-2 / flower", "%.3f / %.3f", GlobalsTeleOp.HOOD_POS, BLUE_UP_V4_HOOD_FLOWER);
            telemetry.addData("Shooter 1 / 2 / flower", "%.0f / %.0f / %.0f ticks/s", BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_1, BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_2, BLUE_UP_V4_SHOOTER_VEL_FLOWER);
            telemetry.addData("Beams b1-b4", beams() + "   (4 preloads -> 1111)");
            telemetry.addData("Batt comp", "%s | INIT battery %.2f V (ref %.1f) -> kF at START %.3f (base %.2f)",
                    BLUE_UP_V5_BATT_COMP ? "ON" : "OFF", initBattery(), BLUE_UP_V5_COMP_REF_V, compKf(), GlobalsTeleOp.SHOOTER_V1_kF);
            telemetry.addData("Pose", poseText());
            telemetry.addData("Log", log.status());
            if (!probe.problems().isEmpty()) telemetry.addData("Probe", probe.problems());
            telemetry.update();
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        // START pressed: set the start pose again, so a bump while waiting in INIT does not matter
        SafePose.set(hardwareMap, follower, sankalp_blue_up_2_tip_flower_park_v4.START);

        // ==================== THE AUTO (made at START, so Dashboard changes during INIT are used) ====================
        shooterSS.velocityOverride = BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_1;

        Path blue = sankalp_blue_up_2_tip_flower_park_v4.gardenToShoot();
        Path green = sankalp_blue_up_2_tip_flower_park_v4.gardenHeadingChange();
        Path toGarden = sankalp_blue_up_2_tip_flower_park_v4.preloadToGarden();
        Path toFlower = sankalp_blue_up_2_tip_flower_park_v4.shootToFlower();
        Path flowerToPark = sankalp_blue_up_2_tip_flower_park_v4.flowerToPark();
        Path toPark = sankalp_blue_up_2_tip_flower_park_v4.shootToPark();

        SequentialCommandGroup auto = new SequentialCommandGroup(

                //ToDo 1. PRELOADS at shoot pose 1 (= START) -> blue UP hive
                step("1 shoot preloads"),
                spinUp(shooterSS),                                                   // flywheel ON
                waitForSpeed(shooterSS, BLUE_UP_V4_PRELOAD_SPINUP_S, () -> BLUE_UP_V4_PRELOAD_READY_TOL),   // preload: speed within +-BLUE_UP_V4_PRELOAD_READY_TOL
                new WaitCommand((long) (BLUE_UP_V4_PRELOAD_DELAY_S * 1000)),          // at speed: wait this long more
                shootAll(robot, intakeSS, shooterSS),                                // shoot, +AUTO_SHOOT_EXTRA_S, flap CLOSE

                //ToDo 2. PRELOAD -> GARDEN, intake (flap CLOSED: garden pollen must not go straight into the shooter)
                step("2 to garden + intake"),
                flapClose(shooterSS),
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                pathLeg("yellow", toGarden, new PathCommand(follower, toGarden, AUTO_PATH_TIMEOUT_S)),
                                nudgeLeg("nudge", new NudgeCommand(follower, toGarden, () -> gardenIntake.wasFull()))   // stuck pollen
                        ),
                        gardenIntake = new IntakeUntilFullCommand(robot, intakeSS, follower, AUTO_GARDEN_INTAKE_S)
                ),

                //ToDo 3. GARDEN -> MID (hold 270) -> turn on the spot to 90 -> SHOOT POSE 2 (hold 90), shoot -> blue DOWN hive
                step("3 garden to shoot", () -> safe("intake", () -> logIntake("INTAKE garden", gardenIntake))),
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                pathLeg("blue", blue, new PathCommand(follower, blue, AUTO_PATH_TIMEOUT_S)),
                                settleLeg("settle-mid", blue.endPose()),                     // STOP at MID before turning
                                turnLeg(new TurnCommand(follower, sankalp_blue_up_2_tip_flower_park_v4.MID_TURNED,   // no driving, only turning
                                        AUTO_TURN_TOLERANCE_DEG, AUTO_TURN_TIMEOUT_S, TurnCommand.Direction.CW)),
                                pathLeg("green", green, new PathCommand(follower, green, AUTO_LONG_PATH_TIMEOUT_S)),
                                settleLeg("settle-shoot", green.endPose())                   // stopped at 90 deg before shooting
                        ),
                        turret(robot, BLUE_UP_V4_TURRET_SHOOT2),                      // turret ready while driving
                        shooterSS.velocityCommand(BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_2)           // shooter speed for shoot pose 2
                ),
                step("4 shoot garden pollen"),
                new WaitCommand((long) (BLUE_UP_V4_SHOT_WAIT_S * 1000)),            // stopped: wait, then shoot
                // shot 2 counts as "at speed" within BLUE_UP_V4_SHOT2_READY_TOL (own value, not SHOOTER_READY_TOL)
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S, () -> BLUE_UP_V4_SHOT2_READY_TOL),

                //ToDo 4. FLOWER: SHOOT -> FLOWER (deploy DOWN + intake), SHOT 3 FROM THE FLOWER (no driving back), PARK from there.
                //        Only if there is time left (BLUE_UP_V4_FLOWER_LATEST_S), else straight from SHOOT to park.
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                step("5 to flower + intake", () -> safe("flower go", () -> log.event(String.format(Locale.US,
                                        "FLOWER: shot 2 done at %.2f s (limit %.1f s) -> going to the flower", matchTimer.seconds(),
                                        BLUE_UP_V4_FLOWER_LATEST_S)))),
                                flapClose(shooterSS),                                        // flower pollen must not go straight in
                                servo2Down(shooterSS),                                       // flower deploy DOWN (servo2 OPEN)
                                shooterSS.velocityCommand(BLUE_UP_V4_SHOOTER_VEL_FLOWER),     // flywheel to the shot 3 speed while driving
                                turret(robot, BLUE_UP_V4_TURRET_FLOWER),                      // turret to the shot 3 aim NOW (moves while
                                                                                             // driving to the flower + intaking, not after)
                                new InstantCommand(() -> {                                   // hood to the shot 3 angle NOW (shots 1 + 2 use
                                    robot.setHood(BLUE_UP_V4_HOOD_FLOWER);                    // HOOD_POS), moves while driving
                                    safe("hood", () -> log.event(String.format(Locale.US, "hood %.3f -> %.3f (shot 3)",
                                            GlobalsTeleOp.HOOD_POS, BLUE_UP_V4_HOOD_FLOWER)));
                                }),
                                new ParallelCommandGroup(
                                        new SequentialCommandGroup(
                                                pathLeg("to-flower", toFlower, new PathCommand(follower, toFlower, AUTO_PATH_TIMEOUT_S)),
                                                // flower nudge: back straight down off the flower + in again, BLUE_UP_V4_FLOWER_NUDGE_TIMES
                                                // times, stops as soon as all 4 beams are broken (pollen stuck at the intake mouth)
                                                nudgeLeg("flower-nudge", new NudgeCommand(follower, toFlower, () -> flowerIntake.wasFull(),
                                                        () -> BLUE_UP_V4_FLOWER_NUDGE_TIMES, () -> BLUE_UP_V4_FLOWER_NUDGE_BACK_IN,
                                                        () -> BLUE_UP_V4_FLOWER_NUDGE_WAIT_S, () -> BLUE_UP_V4_FLOWER_NUDGE_STEP_MAX_S))
                                        ),
                                        // intake + feeder ON, stops when all 4 beams are broken, else BLUE_UP_V4_FLOWER_INTAKE_S after ARRIVING
                                        flowerIntake = new IntakeUntilFullCommand(robot, intakeSS, follower, BLUE_UP_V4_FLOWER_INTAKE_S)
                                ),

                                //ToDo 5. SHOT 3 at the FLOWER, right where the robot is (it holds that spot): flower deploy stays
                                //        (turret is already aimed), wait, then shoot -> blue DOWN hive
                                step("6 shoot from flower", () -> safe("intake", () -> logIntake("INTAKE flower", flowerIntake))),
                                // flower deploy stays DOWN through the shot (goes UP part way into the park path)
                                new WaitCommand((long) (BLUE_UP_V4_FLOWER_SHOT_WAIT_S * 1000)),   // flower pollen: wait, then shoot
                                // shot 3 counts as "at speed" within BLUE_UP_V4_FLOWER_SHOT_READY_TOL (own value, not SHOOTER_READY_TOL)
                                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S, () -> BLUE_UP_V4_FLOWER_SHOT_READY_TOL),

                                //ToDo 6. PARK from the flower (backs straight down off it first), everything off
                                step("7 park"),
                                new InstantCommand(() -> robot.setHood(GlobalsTeleOp.HOOD_POS)),   // hood back to normal
                                new ParallelCommandGroup(
                                        pathLeg("park", flowerToPark, new PathCommand(follower, flowerToPark, AUTO_PATH_TIMEOUT_S)),
                                        stopAllKeepServo2(intakeSS, shooterSS),              // flower deploy still DOWN
                                        new SequentialCommandGroup(                          // flower deploy UP only when the robot
                                                new ParallelRaceGroup(                       // is clear of the flower: this far into
                                                        new AtPathFraction(follower, BLUE_UP_V4_SERVO2_UP_PARK_AT),   // the park path
                                                        new WaitCommand((long) (AUTO_PATH_TIMEOUT_S * 1000))),  // (or path timed out)
                                                servo2Up(shooterSS),
                                                new InstantCommand(() -> safe("servo2 up", () -> log.event(String.format(Locale.US,
                                                        "servo2 UP (flower deploy) in the park path at %.0f %%, pose %s",
                                                        follower.completion() * 100, poseText())))))
                                )
                        ),
                        new SequentialCommandGroup(
                                step("5-6 flower SKIPPED", () -> safe("flower skip", () -> log.event(String.format(Locale.US,
                                        "FLOWER SKIPPED: shot 2 done at %.2f s, later than BLUE_UP_V4_FLOWER_LATEST_S %.1f s -> park",
                                        matchTimer.seconds(), BLUE_UP_V4_FLOWER_LATEST_S)))),
                                step("7 park"),
                                new ParallelCommandGroup(
                                        pathLeg("park", toPark, new PathCommand(follower, toPark, AUTO_PATH_TIMEOUT_S)),
                                        stopAll(intakeSS, shooterSS)
                                )
                        ),
                        () -> matchTimer.seconds() <= BLUE_UP_V4_FLOWER_LATEST_S
                ),
                step("DONE")
        );

        // V5: battery compensation - kF worked out ONCE from the INIT battery, fixed for the whole auto
        startBattery = initBattery();
        shooterSS.kFOverride = BLUE_UP_V5_BATT_COMP ? compKf() : Double.NaN;

        matchTimer.reset();
        log.start();
        Pose p0 = follower.pose();
        Pose s = sankalp_blue_up_2_tip_flower_park_v4.START;
        log.event(String.format(Locale.US, "START pose %s, expected (%.2f, %.2f, %.1f): off by %.2f in, %.1f deg",
                poseText(), s.x(), s.y(), Math.toDegrees(s.heading()), p0.distance(s), headingDiffDeg(s.heading(), p0.heading())));
        log.event(String.format(Locale.US, "used: turret 1 / 2 / flower %.3f / %.3f / %.3f, shooter 1 / 2 / flower %.0f / %.0f / %.0f,"
                        + " spin-up timeout %.1f s, path timeout %.1f / long %.1f s,"
                        + " garden intake %.1f s, flower intake %.1f s, flower only before %.1f s, servo2 up at %.2f of park,"
                        + " wait before shot 2 / flower shot %.2f / %.2f s, turn tolerance %.1f deg / timeout %.1f s, shoot extra %.2f s",
                BLUE_UP_V4_TURRET_SHOOT1, BLUE_UP_V4_TURRET_SHOOT2, BLUE_UP_V4_TURRET_FLOWER,
                BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_1, BLUE_UP_V4_SHOOTER_VEL_SHOOT_POSE_2, BLUE_UP_V4_SHOOTER_VEL_FLOWER,
                AUTO_SPINUP_TIMEOUT_S, AUTO_PATH_TIMEOUT_S, AUTO_LONG_PATH_TIMEOUT_S,
                AUTO_GARDEN_INTAKE_S, BLUE_UP_V4_FLOWER_INTAKE_S, BLUE_UP_V4_FLOWER_LATEST_S,
                BLUE_UP_V4_SERVO2_UP_PARK_AT, BLUE_UP_V4_SHOT_WAIT_S, BLUE_UP_V4_FLOWER_SHOT_WAIT_S,
                AUTO_TURN_TOLERANCE_DEG, AUTO_TURN_TIMEOUT_S, AUTO_SHOOT_EXTRA_S));
        log.event(String.format(Locale.US, "used: preload spin-up max %.1f s, ready tolerance preload +-%.0f, shot 2 +-%.0f, shot 3 (flower) +-%.0f ticks/s",
                BLUE_UP_V4_PRELOAD_SPINUP_S, BLUE_UP_V4_PRELOAD_READY_TOL, BLUE_UP_V4_SHOT2_READY_TOL, BLUE_UP_V4_FLOWER_SHOT_READY_TOL));
        log.event(String.format(Locale.US, "used: battery comp %s, ref %.2f V, max +-%.0f %%; INIT battery %.2f V (%d samples) -> kF %.3f FIXED"
                        + " for the whole auto (SHOOTER_V1_kF %.3f)",
                BLUE_UP_V5_BATT_COMP ? "ON" : "OFF", BLUE_UP_V5_COMP_REF_V, BLUE_UP_V5_COMP_MAX * 100,
                startBattery, battCount, BLUE_UP_V5_BATT_COMP ? compKf() : GlobalsTeleOp.SHOOTER_V1_kF, GlobalsTeleOp.SHOOTER_V1_kF));
        lastLoggedKf = shooterSS.kFUsed;
        CommandScheduler.getInstance().schedule(auto);

        // ==================== RUN LOOP ====================
        while (opModeIsActive()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();   // runs the auto list + subsystem periodic()
            follower.update();                      // drives the robot along the current path
            PoseStore.track(follower, isStopRequested());   // last good pose (not the junk one of the STOP loop)
            if (!isStopRequested()) logRow("RUN");   // the STOP loop reads junk from the hubs: not logged
            if (!isStopRequested()) logKfChange();

            telemetry.addData("Step", step + "   leg " + leg);
            telemetry.addData("Pose", poseText());
            telemetry.addData("Shooter", "%.0f / %.0f  ready %b", shooterSS.velocity, shooterSS.target, shooterSS.isReadyToShoot());
            telemetry.addData("Beams b1-b4", beams());
            telemetry.addData("Intake / feeder", intakeSS.intake + " / " + intakeSS.feeder);
            telemetry.addData("Flap / servo2", shooterSS.flap + " / " + shooterSS.servo2);
            telemetry.addData("Time / loop", "%.1f s / %.1f ms", matchTimer.seconds(), loopMs);
            telemetry.addData("Log", log.status());
            if (lastLogError != null) telemetry.addData("Log error", lastLogError);
            telemetry.update();
        }

        stopEverything();
    }

    // ==================== HELPERS ====================

    /** Sets the telemetry "Step" text (an InstantCommand, so it can sit in the list). */
    private InstantCommand step(String name) {
        return new InstantCommand(() -> step = name);
    }

    /** Same, and also writes result lines to the log (in the SAME command: no extra loop between the steps). */
    private InstantCommand step(String name, Runnable alsoLog) {
        return new InstantCommand(() -> {
            alsoLog.run();
            step = name;
        });
    }

    /** STOP pressed: save the pose for TeleOp, everything off. */
    private void stopEverything() {
        PoseStore.saveAutoEnd(follower);   
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        CommandScheduler.getInstance().reset();
        log.event("STOP, last good pose " + poseText(PoseStore.autoEndPose) + " (saved for TeleOp) | navX glitches ignored: "
                + org.firstinspires.ftc.teamcode.imu.NavxIMU.glitchesIgnored);
        log.close();                               // the writer thread finishes the file by itself
    }

    // ==================== RUN LOG: legs ====================

    /** A path, run exactly as is, with START / END lines. */
    private LoggedCommand pathLeg(String name, Path path, PathCommand cmd) {
        return new LoggedCommand(cmd, () -> safe("leg " + name + " start", () -> {
            leg = name;
            legTimer.reset();
            legStartPose = follower.pose();
            Pose a = path.get(0), e = path.endPose();
            Pose p = legStartPose;
            log.event(String.format(Locale.US,
                    "LEG %s START at %.2f s: pose %s | path (%.2f, %.2f, %.1f) -> (%.2f, %.2f, %.1f) |"
                            + " robot off the path start by %.2f in (fwd %.2f, left %.2f), heading %.1f deg | mode %s",
                    name, matchTimer.seconds(), poseText(), a.x(), a.y(), Math.toDegrees(a.heading()),
                    e.x(), e.y(), Math.toDegrees(e.heading()),
                    p.distance(a), fwdErr(p, a), leftErr(p, a), headingDiffDeg(a.heading(), p.heading()), follower.mode()));
        }), interrupted -> safe("leg " + name + " end", () -> {
            Pose e = path.endPose(), p = follower.pose();
            log.event(String.format(Locale.US,
                    "LEG %s END after %.2f s (%s): pose %s | error to path end %.2f in (fwd %.2f, left %.2f), heading %.1f deg |"
                            + " speed %.1f in/s, turn %.1f deg/s",
                    name, cmd.seconds(), interrupted ? "INTERRUPTED" : cmd.timedOut() ? "TIMED OUT" : "arrived", poseText(),
                    p.distance(e), fwdErr(p, e), leftErr(p, e), headingDiffDeg(e.heading(), p.heading()),
                    speed(), Math.toDegrees(follower.twist().omega)));
            leg = name + "-end";
        }));
    }

    /** A nudge (NudgeCommand), with START / END lines (the per-loop rows show the moves: tgt_x/y = hold pose). */
    private LoggedCommand nudgeLeg(String name, NudgeCommand cmd) {
        return new LoggedCommand(cmd, () -> safe(name + " start", () -> {
            leg = name;
            legTimer.reset();
            Pose o = cmd.outPose();
            log.event(String.format(Locale.US, "LEG %s START at %.2f s: pose %s | out to (%.2f, %.2f) = %.1f in back, %d time(s),"
                            + " wait %.2f s, step max %.2f s | beams %s",
                    name, matchTimer.seconds(), poseText(), o.x(), o.y(), cmd.backIn(), cmd.times(),
                    cmd.waitS(), cmd.stepMaxS(), beams()));
        }), interrupted -> safe(name + " end", () -> {
            log.event(String.format(Locale.US, "LEG %s END after %.2f s (%s, %s): pose %s | beams %s",
                    name, legTimer.seconds(), interrupted ? "INTERRUPTED" : "done", cmd.status(), poseText(), beams()));
            leg = name + "-end";
        }));
    }

    /** Wait until the robot has stopped on a pose (SettleCommand), with START / END lines. */
    private LoggedCommand settleLeg(String name, Pose target) {
        SettleCommand cmd = new SettleCommand(follower, target);
        return new LoggedCommand(cmd, () -> safe(name + " start", () -> {
            leg = name;
            legTimer.reset();
            Pose p = follower.pose();
            log.event(String.format(Locale.US, "LEG %s START at %.2f s: pose %s | target (%.2f, %.2f, %.1f) |"
                            + " off by %.2f in, heading %.1f deg | speed %.1f in/s, turn %.1f deg/s",
                    name, matchTimer.seconds(), poseText(), target.x(), target.y(), Math.toDegrees(target.heading()),
                    p.distance(target), headingDiffDeg(target.heading(), p.heading()), speed(),
                    Math.toDegrees(follower.twist().omega)));
        }), interrupted -> safe(name + " end", () -> {
            Pose p = follower.pose();
            log.event(String.format(Locale.US, "LEG %s END after %.2f s (%s): pose %s | off by %.2f in, heading %.1f deg |"
                            + " speed %.1f in/s, turn %.1f deg/s",
                    name, legTimer.seconds(), interrupted ? "INTERRUPTED" : cmd.timedOut() ? "TIME LIMIT" : "settled",
                    poseText(), p.distance(target), headingDiffDeg(target.heading(), p.heading()), speed(),
                    Math.toDegrees(follower.twist().omega)));
            leg = name + "-end";
        }));
    }

    /** The turn on the spot at MID, run exactly as is, with START / END lines (+ how far the robot slid). */
    private LoggedCommand turnLeg(TurnCommand cmd) {
        Pose target = sankalp_blue_up_2_tip_flower_park_v4.MID_TURNED;
        return new LoggedCommand(cmd, () -> safe("turn start", () -> {
            leg = "turn";
            legTimer.reset();
            legStartPose = follower.pose();
            log.event(String.format(Locale.US, "LEG turn START at %.2f s: pose %s | target (%.2f, %.2f, %.1f) |"
                            + " off target by %.2f in, heading to go %.1f deg | speed %.1f in/s",
                    matchTimer.seconds(), poseText(), target.x(), target.y(), Math.toDegrees(target.heading()),
                    legStartPose.distance(target), headingDiffDeg(target.heading(), legStartPose.heading()), speed()));
        }), interrupted -> safe("turn end", () -> {
            Pose p = follower.pose();
            log.event(String.format(Locale.US, "LEG turn END after %.2f s (%s): pose %s | heading error %.1f deg |"
                            + " slid %.2f in during the turn (from turn start), %.2f in from MID | turn rate %.1f deg/s",
                    legTimer.seconds(), interrupted ? "INTERRUPTED"
                            : Math.abs(headingDiffDeg(target.heading(), p.heading())) <= AUTO_TURN_TOLERANCE_DEG ? "reached" : "TIMED OUT",
                    poseText(), headingDiffDeg(target.heading(), p.heading()),
                    p.distance(legStartPose), p.distance(target), Math.toDegrees(follower.twist().omega)));
            leg = "turn-end";
        }));
    }

    /** Runs a log action; an error in it is logged, never thrown (the auto keeps running). */
    private void safe(String where, Runnable r) {
        try {
            r.run();
        } catch (RuntimeException e) {
            logError(where, e);
        }
    }

    /** E line: how an intake ended + the beams. */
    private void logIntake(String name, IntakeUntilFullCommand intake) {
        log.event(String.format(Locale.US, "%s %s at %.2f s, beams %s",
                name, intake.wasFull() ? "FULL" : "timed out (not full)", matchTimer.seconds(), beams()));
    }

    // ==================== RUN LOG: file + samples ====================

    /** The file, its columns (same order as logRow) and the settings of this run. */
    private void startLog() {
        log = new RobotLogger("blue_up_2_tip_flower_v5",
                // time + where in the auto
                RobotLogger.text("phase", true), RobotLogger.num("t_s", 3), RobotLogger.num("loop_ms", 1),
                RobotLogger.text("step", true), RobotLogger.text("leg", true), RobotLogger.num("leg_t", 3),
                RobotLogger.num("batt_v", 2),
                // pose + motion (robot frame: vx forward, vy left)
                RobotLogger.num("x", 2), RobotLogger.num("y", 2), RobotLogger.num("h_deg", 2),
                RobotLogger.num("vx_ips", 1), RobotLogger.num("vy_ips", 1), RobotLogger.num("speed_ips", 1),
                RobotLogger.num("turn_dps", 1),
                // follower: what it is driving to
                RobotLogger.text("mode", true), RobotLogger.num("tgt_x", 2), RobotLogger.num("tgt_y", 2), RobotLogger.num("tgt_h", 2),
                RobotLogger.num("err_in", 2), RobotLogger.num("err_fwd", 2), RobotLogger.num("err_left", 2),
                RobotLogger.num("err_h_deg", 2),
                // Foresight
                RobotLogger.num("fs_trans_err", 2), RobotLogger.num("fs_head_err", 2), RobotLogger.num("fs_tgt_vel", 1),
                RobotLogger.num("tan_vel", 1), RobotLogger.flag("braking", true), RobotLogger.num("completion", 3),
                RobotLogger.num("param_t", 3), RobotLogger.num("remaining_in", 2), RobotLogger.num("to_end_in", 2),
                RobotLogger.flag("c_vel", true), RobotLogger.flag("c_trans", true), RobotLogger.flag("c_head", true),
                RobotLogger.flag("c_param", true), RobotLogger.flag("c_timeout", true), RobotLogger.flag("at_end", true),
                // drive output
                RobotLogger.num("pw_fwd", 3), RobotLogger.num("pw_strafe", 3), RobotLogger.num("pw_turn", 3),
                RobotLogger.num("pw_scale", 3),
                RobotLogger.num("w_fl", 3), RobotLogger.num("w_fr", 3), RobotLogger.num("w_bl", 3), RobotLogger.num("w_br", 3),
                RobotLogger.num("head_pw", 3), RobotLogger.num("head_ff", 3), RobotLogger.num("normal_ff", 3),
                RobotLogger.num("drive_vx", 3), RobotLogger.num("drive_vy", 3),
                RobotLogger.num("trans_vx", 3), RobotLogger.num("trans_vy", 3),
                // localizer raw
                RobotLogger.num("pod_x_ticks", 0), RobotLogger.num("pod_y_ticks", 0), RobotLogger.num("imu_deg", 2),
                // mechanisms (as V2 LOG)
                RobotLogger.flag("b1", true), RobotLogger.flag("b2", true), RobotLogger.flag("b3", true), RobotLogger.flag("b4", true),
                RobotLogger.text("intake", true), RobotLogger.num("intake_pwr", 2),
                RobotLogger.text("feeder", true), RobotLogger.num("feeder_pwr", 2),
                RobotLogger.text("flap", true), RobotLogger.text("servo2", true), RobotLogger.num("turret", 3, true),
                RobotLogger.text("shooter", true), RobotLogger.num("sh_target", 0, true), RobotLogger.num("sh_vel", 0),
                RobotLogger.num("sh_v1", 0), RobotLogger.num("sh_v2", 0), RobotLogger.num("sh_err", 0),
                RobotLogger.flag("sh_ready", true), RobotLogger.flag("sh_hub1", true), RobotLogger.flag("sh_hub2", true),
                RobotLogger.flag("sh_runaway1", true), RobotLogger.flag("sh_runaway2", true),
                RobotLogger.num("batt_init", 2, true), RobotLogger.num("kf_used", 3, true));

        log.comment("Blue Up 2 Tip Flower Park V5 LOG (= Blue V4 + battery compensation) - alliance BLUE, paths autopaths/bluepaths/sankalp_blue_up_2_tip_flower_park_v4");
        log.comment("legs: yellow start -> garden (hold 90) | blue garden -> MID (hold 90) | turn on the spot at MID to "
                + sankalp_blue_up_2_tip_flower_park_v4.MID_TURN_HEADING_DEG + " | green MID -> shoot (line, hold 270) | to-flower shoot -> flower (hold 270), shot 3 at the flower"
                + " | park flower -> park (hold 270; shoot -> park if the flower is skipped)");
        log.comment("poses: " + p("START", sankalp_blue_up_2_tip_flower_park_v4.START) + p("GARDEN", sankalp_blue_up_2_tip_flower_park_v4.GARDEN)
                + p("MID", sankalp_blue_up_2_tip_flower_park_v4.MID) + p("MID_TURNED", sankalp_blue_up_2_tip_flower_park_v4.MID_TURNED)
                + p("SHOOT", sankalp_blue_up_2_tip_flower_park_v4.SHOOT) + p("FLOWER", sankalp_blue_up_2_tip_flower_park_v4.FLOWER)
                + p("PARK", sankalp_blue_up_2_tip_flower_park_v4.PARK)
                + p("GARDEN_CONTROL", sankalp_blue_up_2_tip_flower_park_v4.GARDEN_CONTROL) + p("MID_CONTROL", sankalp_blue_up_2_tip_flower_park_v4.MID_CONTROL)
                + p("FLOWER_CONTROL", sankalp_blue_up_2_tip_flower_park_v4.FLOWER_CONTROL)
                + p("FLOWER_PARK_CONTROL", sankalp_blue_up_2_tip_flower_park_v4.FLOWER_PARK_CONTROL));
        log.comment("units: ms since INIT, t_s since START, leg_t since the leg started, in / deg, vx forward + vy left in/s"
                + " (robot frame), turn deg/s CCW+, tgt = point Pedro drives to (FOLLOW: closest path point, HOLD: hold pose),"
                + " err = target - robot (err_fwd / err_left in robot frame; err_left < 0 = target is to the RIGHT),"
                + " fs_* = Foresight's own errors (fs_head_err deg), pw_* = drive powers asked, w_* = wheel powers,"
                + " c_* = Foresight end conditions, pod ticks = raw encoder (before direction), imu_deg = navX heading used");
        log.comment("INIT: one sample every " + (int) INIT_LOG_MS + " ms, RUN: every loop.");
        log.comment("probe: " + (probe.problems().isEmpty() ? "all Pedro fields found" : probe.problems()));
        log.comment("follower.holdEnd = " + follower.holdEnd.get() + ", NavxIMU.CALIBRATION_TIMEOUT_SECONDS = " + NavxIMU.CALIBRATION_TIMEOUT_SECONDS);
        PedroProbe.dumpConfig(log, "foresight", Constants.foresightConfig);
        PedroProbe.dumpConfig(log, "localizer", Constants.localizerConfig);
        PedroProbe.dumpConfig(log, "drivetrain", Constants.drivetrainConfig);
        log.settings(GlobalsAuto.class);
        log.settings(GlobalsTeleOp.class);
    }

    // ==================== V5: BATTERY COMPENSATION ====================

    private double lastLoggedKf = Double.NaN;

    private final double[] battSamples = new double[10];   // last 1 s of INIT (one every 100 ms)
    private int battCount = 0, battNext = 0;
    private double lastBattSample = Double.NaN;
    private double startBattery = Double.NaN;

    /** INIT: keeps the last 10 battery readings (the shooter reads the voltage every 100 ms; nothing is running). */
    private void sampleInitBattery() {
        double v = shooterSS.voltage;
        if (v > 1 && v != lastBattSample) {
            lastBattSample = v;
            battSamples[battNext] = v;
            battNext = (battNext + 1) % battSamples.length;
            if (battCount < battSamples.length) battCount++;
        }
    }

    /** Average of the INIT samples (NaN if none yet). */
    private double initBattery() {
        if (battCount == 0) return Double.NaN;
        double sum = 0;
        for (int i = 0; i < battCount; i++) sum += battSamples[i];
        return sum / battCount;
    }

    /** kF = SHOOTER_V1_kF x BLUE_UP_V5_COMP_REF_V / INIT battery, at most +-BLUE_UP_V5_COMP_MAX. No battery -> SHOOTER_V1_kF. */
    private double compKf() {
        double base = GlobalsTeleOp.SHOOTER_V1_kF;
        double v = initBattery();
        if (Double.isNaN(v) || v < 8 || BLUE_UP_V5_COMP_REF_V < 8) return base;
        double max = Range.clip(BLUE_UP_V5_COMP_MAX, 0, 0.3);
        return base * Range.clip(BLUE_UP_V5_COMP_REF_V / v, 1 - max, 1 + max);
    }

    /** One E line when a new kF was sent to the hub (once after START with the comp on). */
    private void logKfChange() {
        double k = shooterSS.kFUsed;
        if (!Double.isNaN(k) && k != lastLoggedKf) {
            lastLoggedKf = k;
            safe("kf", () -> log.event(String.format(Locale.US, "kF sent to the hub: %.3f at %.2f s (INIT battery %.2f V, flap %s)",
                    k, matchTimer.seconds(), startBattery, shooterSS.flap)));
        }
    }

    /** One sample - only values this loop already has (no hub reads). Same order as the columns in startLog(). */
    private void logRow(String phase) {
        try {
            logRowUnsafe(phase);
        } catch (RuntimeException e) {
            log.commit();                       // finish the row (missing cells empty) so the next one works
            logError("sample", e);
        }
    }

    /** First error of each kind -> one E line + telemetry; the auto keeps running. */
    private void logError(String where, RuntimeException e) {
        if (logErrors++ < 5) log.event("LOG ERROR in " + where + " (auto keeps running): " + e);
        lastLogError = where + ": " + e;
    }

    private int logErrors = 0;
    private String lastLogError = null;

    private void logRowUnsafe(String phase) {
        Pose p = follower.pose();
        Twist v = follower.twist();
        Follower.Mode mode = follower.mode();
        Pose tgt = mode == Follower.Mode.FOLLOW && foresight != null ? foresight.closestPose()
                : mode == Follower.Mode.HOLD ? probe.holdPose() : null;
        DrivePowers dp = probe.drivePowers();
        boolean run = "RUN".equals(phase);

        log.row();
        log.add(phase);
        log.add(run ? matchTimer.seconds() : Double.NaN);
        log.add(loopMs);
        log.add(step);
        log.add(leg);
        log.add(run ? legTimer.seconds() : Double.NaN);
        log.add(shooterSS.voltage);

        log.add(p.x());
        log.add(p.y());
        log.add(Math.toDegrees(p.heading()));
        log.add(v.vx);
        log.add(v.vy);
        log.add(Math.hypot(v.vx, v.vy));
        log.add(Math.toDegrees(v.omega));

        log.add(mode);
        if (tgt != null) {
            log.add(tgt.x());
            log.add(tgt.y());
            log.add(Math.toDegrees(tgt.heading()));
            log.add(p.distance(tgt));
            log.add(fwdErr(p, tgt));
            log.add(leftErr(p, tgt));
            log.add(headingDiffDeg(tgt.heading(), p.heading()));
        } else {
            for (int i = 0; i < 7; i++) log.add(Double.NaN);
        }

        if (foresight != null) {
            log.add(foresight.translationalError());
            log.add(Math.toDegrees(foresight.headingError()));
            log.add(foresight.targetVelocity());
            log.add(probe.debug("tangentialSpeed"));   // NOT follower.tangentialVelocity(): crashes before the first path
            log.add(foresight.isBraking());
            log.add(follower.completion());
            log.add(follower.parametricCompletion());
            log.add(follower.remainingDistance());
            log.add(follower.distanceToEndpoint());
            log.add(foresight.velocityCondition());
            log.add(foresight.translationalCondition());
            log.add(foresight.headingCondition());
            log.add(foresight.parametricCondition());
            log.add(foresight.timeoutCondition());
            log.add(follower.atParametricEnd());
        } else {
            for (int i = 0; i < 15; i++) log.add(Double.NaN);
        }

        log.add(dp == null ? Double.NaN : dp.forward());
        log.add(dp == null ? Double.NaN : dp.strafe());
        log.add(dp == null ? Double.NaN : dp.turn());
        log.add(probe.powerScale());
        log.add(probe.wheel(0));
        log.add(probe.wheel(1));
        log.add(probe.wheel(2));
        log.add(probe.wheel(3));
        log.add(probe.debug("headingPower"));
        log.add(probe.debug("headingFeedforward"));
        log.add(probe.debug("normalFeedforward"));
        log.add(probe.debugVec("driveVector", 0));
        log.add(probe.debugVec("driveVector", 1));
        log.add(probe.debugVec("translationalVector", 0));
        log.add(probe.debugVec("translationalVector", 1));

        log.add(probe.xPodTicks());
        log.add(probe.yPodTicks());
        log.add(probe.imuDeg());

        log.add(robot.isB1Broken());
        log.add(robot.isB2Broken());
        log.add(robot.isB3Broken());
        log.add(robot.isB4Broken());
        log.add(intakeSS.intake);
        log.add(intakeSS.intakePower);
        log.add(intakeSS.feeder);
        log.add(intakeSS.feederPower);
        log.add(shooterSS.flap);
        log.add(shooterSS.servo2);
        log.add(robot.turretPos);
        log.add(shooterSS.shooter);
        log.add(shooterSS.target);
        log.add(shooterSS.velocity);
        log.add(shooterSS.v1);
        log.add(shooterSS.v2);
        log.add(shooterSS.target - shooterSS.velocity);
        log.add(shooterSS.isReadyToShoot());
        log.add(shooterSS.hub1);
        log.add(shooterSS.hub2);
        log.add(shooterSS.runaway1);
        log.add(shooterSS.runaway2);
        log.add(startBattery);
        log.add(shooterSS.kFUsed);
        log.commit();
    }

    // ==================== small math (no new objects) ====================

    /** target - robot, along the robot's front (in). */
    private static double fwdErr(Pose robotPose, Pose target) {
        double dx = target.x() - robotPose.x(), dy = target.y() - robotPose.y(), h = robotPose.heading();
        return dx * Math.cos(h) + dy * Math.sin(h);
    }

    /** target - robot, to the robot's LEFT (in); negative = target is to the right. */
    private static double leftErr(Pose robotPose, Pose target) {
        double dx = target.x() - robotPose.x(), dy = target.y() - robotPose.y(), h = robotPose.heading();
        return -dx * Math.sin(h) + dy * Math.cos(h);
    }

    /** target - actual heading, -180..180 deg (positive = robot has to turn CCW / left). */
    private static double headingDiffDeg(double targetRad, double actualRad) {
        return Math.toDegrees(Angle.normalizeSigned(targetRad - actualRad));
    }

    private double speed() {
        Twist v = follower.twist();
        return Math.hypot(v.vx, v.vy);
    }

    private static String p(String name, Pose q) {
        return String.format(Locale.US, "%s (%.2f, %.2f, %.1f)  ", name, q.x(), q.y(), Math.toDegrees(q.heading()));
    }

    private String beams() {
        return (robot.isB1Broken() ? "1" : "0") + (robot.isB2Broken() ? "1" : "0")
                + (robot.isB3Broken() ? "1" : "0") + (robot.isB4Broken() ? "1" : "0");
    }

    private String poseText() {
        return poseText(follower.pose());
    }

    private static String poseText(Pose p) {
        if (p == null) return "-";
        return String.format(Locale.US, "x %.2f  y %.2f  h %.2f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
