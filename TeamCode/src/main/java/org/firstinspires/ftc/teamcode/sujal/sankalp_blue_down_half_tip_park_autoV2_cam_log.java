package org.firstinspires.ftc.teamcode.sujal;

import org.firstinspires.ftc.teamcode.hardware.SafePose;

import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.flapClose;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.servo2Down;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.servo2Up;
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
import com.arcrobotics.ftclib.command.WaitUntilCommand;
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

import org.firstinspires.ftc.teamcode.autopaths.bluepaths.sankalp_blue_down_half_tip_park_v2;
import org.firstinspires.ftc.teamcode.commands.AtPathFraction;
import org.firstinspires.ftc.teamcode.commands.IntakeUntilFullCommand;
import org.firstinspires.ftc.teamcode.commands.NudgeCommand;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.hardware.GlobalsAuto;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.imu.NavxIMU;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.util.PoseStore;
import org.firstinspires.ftc.teamcode.vision.TipDetector;

import java.util.Locale;

/*
 * BLUE DOWN - HALF TIP + FLOWER + park, V2 CAM LOG (sujal), 2026-12-30 = the RED one turned 180 deg (bluepaths file,
 * Alliance BLUE, BLUE_DOWN_V2_* values, blue cell tags TIP_CAM_BLUE_FIRST_TAG). Red original:
 * RED DOWN - HALF TIP + FLOWER + park, V2 CAM LOG (sujal), 2026-12-29. = Red Down Half Tip Park V2 LOG, but instead of the
 * fixed start delay the webcam watches our hive cell (vision/TipDetector, GlobalsAuto TIP_CAM_*):
 *   1 flywheel ON + WAIT FOR THE TIP: shoot as soon as the cell has tipped up (+ TIP_CAM_AFTER_TIP_WAIT_S).
 *     No tip by TIP_CAM_LATEST_S -> TIP_CAM_SHOOT_IF_NO_TIP: shoot anyway (true) or keep the pollen + park (false).
 *     Camera not working (or nothing to compare with) -> the old fixed delay BLUE_DOWN_V2_START_DELAY_S, then shoot.
 *     The camera is closed right after this decision (frees the CPU for the paths).
 *   The rest is exactly V2 LOG:
 *   2 preload shot at START -> blue DOWN hive
 *   -> 3 START -> FLOWER (flower deploy DOWN = servo2 OPEN, turret + hood + flywheel to the flower shot, intake + nudge)
 *   -> 4 FLOWER SHOT from where the robot stopped (flower deploy still DOWN, wait, shoot -> blue DOWN hive) -> 5 park from the flower.
 *   Steps 3-4 only if the preload shot is done before BLUE_DOWN_V2_FLOWER_LATEST_S (else START -> park, logged).
 * Paths: autopaths/bluepaths/sankalp_blue_down_half_tip_park_v2. Numbers: GlobalsAuto BLUE_DOWN_V2_* + AUTO_*
 * (the flower values started as copies of RED_UP_V4_*: same flower spot - tune them here without touching V4).
 *
 * RUN LOG -> Control Hub robotlogs/blue_down_half_v2_cam_<date_time>.csv  (sujal/RobotLogger, own thread)
 *   INIT: every GlobalsAuto + GlobalsTeleOp value, the whole Pedro config, the path poses; a sample every INIT_LOG_MS.
 *   RUN, EVERY loop: pose, speed, follower target + error, Foresight, drive powers, raw pods + navX, beams,
 *         intake / feeder, flap, servo2, turret, shooter.
 *   E lines: every change + each leg START / END (to-flower, flower-nudge, park), intake result, the flower skip decision.
 */
@Autonomous(name = "Blue Down Half Tip Park V2 CAM LOG", group = "Blue", preselectTeleOp = "Simple TeleOp 1 (Cycles, hub PIDF)")
public class sankalp_blue_down_half_tip_park_autoV2_cam_log extends LinearOpMode {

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
    private IntakeUntilFullCommand flowerIntake;

    // ---- tip camera ----
    private TipDetector tip;
    private boolean camAtStart = false;      // camera could decide at START (else: fixed delay)
    private boolean tipDecided = false;
    private boolean shootPreload = true;      // false only when no tip + TIP_CAM_SHOOT_IF_NO_TIP false

    @Override
    public void runOpMode() {

        // ==================== SETUP (runs once when INIT is pressed) ====================
        CommandScheduler.getInstance().reset();

        robot.init(hardwareMap);                                   // bulk caching MANUAL -> clearBulkCache() every loop
        RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);     // TeleOp + turret hive choice use this
        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem1(robot);
        shooterSS.velocityOverride = BLUE_DOWN_V2_SHOOTER_VEL_PRELOAD;            // this auto's shooter speed (TeleOp keeps its own)

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, sankalp_blue_down_half_tip_park_v2.START);         // robot must be placed exactly here
        follower.update();
        probe = new PedroProbe(follower);
        foresight = probe.foresight();
        startLog();
        tip = new TipDetector(hardwareMap, TIP_CAM_BLUE_FIRST_TAG, false);   // webcam opens in the background, learns the
                                                                             // LOWERED cell during INIT (baseline)
        if (tip.error() != null) log.event("TIP CAM: " + tip.error());

        // init positions: shooter OFF, flap + servo2 CLOSED, hood HOOD_POS, intake OFF ... then turret at the preload shot
        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, BLUE_DOWN_V2_TURRET_PRELOAD)
        ));

        // ==================== INIT LOOP (until START is pressed) ====================
        while (opModeInInit()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            robot.clearBulkCache();                  // fresh sensor readings this loop
            CommandScheduler.getInstance().run();    // runs the init commands above + subsystem periodic()
            follower.update();
            tip.update();                            // camera: newest frame -> baseline of the lowered cell
            if (initLogTimer.milliseconds() >= INIT_LOG_MS) {
                initLogTimer.reset();
                logRow("INIT");
            }

            telemetry.addLine("BLUE DOWN HALF TIP PARK V2 CAM LOG - robot at START (112.75, 8.75) facing DOWN (270)");
            telemetry.addData("TIP CAM", "%s   fps %.0f   tags %s", tip.state(), tip.fps(), tip.seenText());
            telemetry.addData("TIP CAM baseline", tip.baselineText());
            telemetry.addLine(tip.baselineTags() >= 2 ? "TIP CAM READY (waits for the tip, max " + TIP_CAM_LATEST_S + " s)"
                    : tip.canDetect() ? "TIP CAM: tags NOT learned - only the height backup will work. Check aim / exposure!"
                    : "TIP CAM NOT WORKING -> fixed start delay " + BLUE_DOWN_V2_START_DELAY_S + " s");
            if (tip.error() != null) telemetry.addData("TIP CAM error", tip.error());
            telemetry.addData("Turret preload / flower", "%.3f / %.3f", BLUE_DOWN_V2_TURRET_PRELOAD, BLUE_DOWN_V2_TURRET_FLOWER);
            telemetry.addData("Hood preload / flower", "%.3f / %.3f", GlobalsTeleOp.HOOD_POS, BLUE_DOWN_V2_HOOD_FLOWER);
            telemetry.addData("Shooter preload / flower", "%.0f / %.0f ticks/s", BLUE_DOWN_V2_SHOOTER_VEL_PRELOAD, BLUE_DOWN_V2_SHOOTER_VEL_FLOWER);
            telemetry.addData("Wait for tip max / no-cam delay", "%.1f / %.1f s", TIP_CAM_LATEST_S, BLUE_DOWN_V2_START_DELAY_S);
            telemetry.addData("Beams b1-b4", beams() + "   (4 preloads -> 1111)");
            telemetry.addData("Pose", poseText());
            telemetry.addData("Log", log.status());
            if (!probe.problems().isEmpty()) telemetry.addData("Probe", probe.problems());
            telemetry.update();
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        // START: freeze the baseline, from now on watch for the tip
        tip.arm();
        camAtStart = tip.canDetect();

        // START pressed: set the start pose again, so a bump while waiting in INIT does not matter
        SafePose.set(hardwareMap, follower, sankalp_blue_down_half_tip_park_v2.START);

        // ==================== THE AUTO (made at START, so Dashboard changes during INIT are used) ====================
        shooterSS.velocityOverride = BLUE_DOWN_V2_SHOOTER_VEL_PRELOAD;

        Path toFlower = sankalp_blue_down_half_tip_park_v2.startToFlower();
        Path flowerToPark = sankalp_blue_down_half_tip_park_v2.flowerToPark();
        Path toPark = sankalp_blue_down_half_tip_park_v2.startToPark();

        SequentialCommandGroup auto = new SequentialCommandGroup(

                //ToDo 1. WAIT FOR THE TIP (camera), flywheel already spinning. Shoot when tipped, or at the limit.
                step("1 spin up + wait for TIP"),
                spinUp(shooterSS),                                                   // flywheel ON (spins while waiting)
                new WaitUntilCommand(this::tipWaitOver),                             // tipped / limit / camera broken
                new InstantCommand(this::decideTip),                                 // log it, camera OFF
                new ConditionalCommand(
                        new WaitCommand((long) (TIP_CAM_AFTER_TIP_WAIT_S * 1000)),  // cell settles after the tip
                        new InstantCommand(),
                        () -> tip.isTipped()),

                new ConditionalCommand(
                new SequentialCommandGroup(
                step("2 shoot preloads"),
                speedThenShoot(robot, intakeSS, shooterSS, BLUE_DOWN_V2_PRELOAD_SPINUP_S, () -> BLUE_DOWN_V2_PRELOAD_READY_TOL),   // preload: speed within
                                                                                     // +-BLUE_DOWN_V2_PRELOAD_READY_TOL (max BLUE_DOWN_V2_PRELOAD_SPINUP_S), shoot,
                                                                                     // +AUTO_SHOOT_EXTRA_S, flap CLOSE

                //ToDo 2. FLOWER: START -> FLOWER (deploy DOWN + intake + nudge), FLOWER SHOT from there, PARK from there.
                //        Only if there is time left (BLUE_DOWN_V2_FLOWER_LATEST_S), else straight from START to park.
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                step("3 to flower + intake", () -> safe("flower go", () -> log.event(String.format(Locale.US,
                                        "FLOWER: preload shot done at %.2f s (limit %.1f s) -> going to the flower", matchTimer.seconds(),
                                        BLUE_DOWN_V2_FLOWER_LATEST_S)))),
                                flapClose(shooterSS),                                        // flower pollen must not go straight in
                                servo2Down(shooterSS),                                       // flower deploy DOWN (servo2 OPEN)
                                shooterSS.velocityCommand(BLUE_DOWN_V2_SHOOTER_VEL_FLOWER),   // flywheel to the flower shot speed while driving
                                turret(robot, BLUE_DOWN_V2_TURRET_FLOWER),                    // turret to the flower shot aim NOW (while driving)
                                new InstantCommand(() -> {                                   // hood to the flower shot angle NOW (the preload
                                    robot.setHood(BLUE_DOWN_V2_HOOD_FLOWER);                  // shot uses HOOD_POS), moves while driving
                                    safe("hood", () -> log.event(String.format(Locale.US, "hood %.3f -> %.3f (flower shot)",
                                            GlobalsTeleOp.HOOD_POS, BLUE_DOWN_V2_HOOD_FLOWER)));
                                }),
                                new ParallelCommandGroup(
                                        new SequentialCommandGroup(
                                                pathLeg("to-flower", toFlower, new PathCommand(follower, toFlower, AUTO_PATH_TIMEOUT_S)),
                                                // flower nudge: back straight down off the flower + in again, BLUE_DOWN_V2_FLOWER_NUDGE_TIMES
                                                // times, stops as soon as all 4 beams are broken (pollen stuck at the intake mouth)
                                                nudgeLeg("flower-nudge", new NudgeCommand(follower, toFlower, () -> flowerIntake.wasFull(),
                                                        () -> BLUE_DOWN_V2_FLOWER_NUDGE_TIMES, () -> BLUE_DOWN_V2_FLOWER_NUDGE_BACK_IN,
                                                        () -> BLUE_DOWN_V2_FLOWER_NUDGE_WAIT_S, () -> BLUE_DOWN_V2_FLOWER_NUDGE_STEP_MAX_S))
                                        ),
                                        // intake + feeder ON, stops when all 4 beams are broken, else BLUE_DOWN_V2_FLOWER_INTAKE_S after ARRIVING
                                        flowerIntake = new IntakeUntilFullCommand(robot, intakeSS, follower, BLUE_DOWN_V2_FLOWER_INTAKE_S)
                                ),

                                //ToDo 3. FLOWER SHOT, right where the robot is (it holds that spot): flower deploy stays
                                //        (turret + hood already set), wait, then shoot -> blue DOWN hive
                                step("4 shoot from flower", () -> safe("intake", () -> logIntake("INTAKE flower", flowerIntake))),
                                // flower deploy stays DOWN through the shot (goes UP part way into the park path)
                                new WaitCommand((long) (BLUE_DOWN_V2_FLOWER_SHOT_WAIT_S * 1000)),   // flower pollen: wait, then shoot
                                // flower shot counts as "at speed" within BLUE_DOWN_V2_SHOT_READY_TOL (own value, not SHOOTER_READY_TOL)
                                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S, () -> BLUE_DOWN_V2_SHOT_READY_TOL),

                                //ToDo 4. PARK from the flower (backs straight down off it first), everything off
                                step("5 park"),
                                new InstantCommand(() -> robot.setHood(GlobalsTeleOp.HOOD_POS)),   // hood back to normal
                                new ParallelCommandGroup(
                                        pathLeg("park", flowerToPark, new PathCommand(follower, flowerToPark, AUTO_PATH_TIMEOUT_S)),
                                        stopAllKeepServo2(intakeSS, shooterSS),              // flower deploy still DOWN
                                        new SequentialCommandGroup(                          // flower deploy UP only when the robot
                                                new ParallelRaceGroup(                       // is clear of the flower: this far into
                                                        new AtPathFraction(follower, BLUE_DOWN_V2_SERVO2_UP_PARK_AT),   // the park path
                                                        new WaitCommand((long) (AUTO_PATH_TIMEOUT_S * 1000))),  // (or path timed out)
                                                servo2Up(shooterSS),
                                                new InstantCommand(() -> safe("servo2 up", () -> log.event(String.format(Locale.US,
                                                        "servo2 UP (flower deploy) in the park path at %.0f %%, pose %s",
                                                        follower.completion() * 100, poseText())))))
                                )
                        ),
                        new SequentialCommandGroup(
                                step("3-4 flower SKIPPED", () -> safe("flower skip", () -> log.event(String.format(Locale.US,
                                        "FLOWER SKIPPED: preload shot done at %.2f s, later than BLUE_DOWN_V2_FLOWER_LATEST_S %.1f s -> park",
                                        matchTimer.seconds(), BLUE_DOWN_V2_FLOWER_LATEST_S)))),
                                step("5 park"),
                                new ParallelCommandGroup(
                                        pathLeg("park", toPark, new PathCommand(follower, toPark, AUTO_PATH_TIMEOUT_S)),
                                        stopAll(intakeSS, shooterSS)
                                )
                        ),
                        () -> matchTimer.seconds() <= BLUE_DOWN_V2_FLOWER_LATEST_S
                )
                ),
                // NO TIP + TIP_CAM_SHOOT_IF_NO_TIP false: keep the pollen, straight to park
                new SequentialCommandGroup(
                        step("2-4 NO SHOT (no tip)"),
                        step("5 park"),
                        new ParallelCommandGroup(
                                pathLeg("park", toPark, new PathCommand(follower, toPark, AUTO_PATH_TIMEOUT_S)),
                                stopAll(intakeSS, shooterSS)
                        )
                ),
                () -> shootPreload
                ),
                step("DONE")
        );

        matchTimer.reset();
        log.start();
        Pose p0 = follower.pose();
        Pose s = sankalp_blue_down_half_tip_park_v2.START;
        log.event(String.format(Locale.US, "START pose %s, expected (%.2f, %.2f, %.1f): off by %.2f in, %.1f deg",
                poseText(), s.x(), s.y(), Math.toDegrees(s.heading()), p0.distance(s), headingDiffDeg(s.heading(), p0.heading())));
        log.event(String.format(Locale.US, "used: turret preload / flower %.3f / %.3f, shooter preload / flower %.0f / %.0f,"
                        + " hood preload / flower %.3f / %.3f, no-cam start delay %.1f s, spin-up timeout %.1f s, path timeout %.1f s,"
                        + " flower intake %.1f s, flower only before %.1f s, servo2 up at %.2f of park, wait before flower shot %.2f s, preload ready +-%.0f (max %.1f s), flower shot ready +-%.0f,"
                        + " flower nudge %d x %.1f in (wait %.2f s, step max %.2f s), shoot extra %.2f s",
                BLUE_DOWN_V2_TURRET_PRELOAD, BLUE_DOWN_V2_TURRET_FLOWER, BLUE_DOWN_V2_SHOOTER_VEL_PRELOAD, BLUE_DOWN_V2_SHOOTER_VEL_FLOWER,
                GlobalsTeleOp.HOOD_POS, BLUE_DOWN_V2_HOOD_FLOWER, BLUE_DOWN_V2_START_DELAY_S, AUTO_SPINUP_TIMEOUT_S, AUTO_PATH_TIMEOUT_S,
                BLUE_DOWN_V2_FLOWER_INTAKE_S, BLUE_DOWN_V2_FLOWER_LATEST_S, BLUE_DOWN_V2_SERVO2_UP_PARK_AT, BLUE_DOWN_V2_FLOWER_SHOT_WAIT_S, BLUE_DOWN_V2_PRELOAD_READY_TOL, BLUE_DOWN_V2_PRELOAD_SPINUP_S, BLUE_DOWN_V2_SHOT_READY_TOL,
                BLUE_DOWN_V2_FLOWER_NUDGE_TIMES, BLUE_DOWN_V2_FLOWER_NUDGE_BACK_IN, BLUE_DOWN_V2_FLOWER_NUDGE_WAIT_S,
                BLUE_DOWN_V2_FLOWER_NUDGE_STEP_MAX_S, AUTO_SHOOT_EXTRA_S));
        log.event(String.format(Locale.US, "TIP CAM at START: %s, can decide %b, baseline %d tag(s) [%s], fps %.0f, camera %s |"
                        + " rise %.1f in, confirm %d frames + %.2f s, after-tip wait %.2f s, latest %.1f s, shoot if no tip %b,"
                        + " height backup %b (lens %.1f in, pitch %.1f, upside down %b, tipped > %.1f in)",
                tip.state(), camAtStart, tip.baselineTags(), tip.baselineText(), tip.fps(), tip.controlsText(),
                TIP_CAM_RISE_IN, TIP_CAM_CONFIRM_FRAMES, TIP_CAM_CONFIRM_S, TIP_CAM_AFTER_TIP_WAIT_S, TIP_CAM_LATEST_S,
                TIP_CAM_SHOOT_IF_NO_TIP, TIP_CAM_USE_HEIGHT_BACKUP, TIP_CAM_HEIGHT_IN, TIP_CAM_PITCH_DEG, TIP_CAM_UPSIDE_DOWN,
                TIP_CAM_TIPPED_HEIGHT_IN));
        if (!camAtStart) log.event("TIP CAM cannot decide (" + tip.state() + (tip.error() != null ? ", " + tip.error() : "")
                + ") -> fixed start delay " + BLUE_DOWN_V2_START_DELAY_S + " s, then shoot");
        CommandScheduler.getInstance().schedule(auto);

        // ==================== RUN LOOP ====================
        while (opModeIsActive()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();   // runs the auto list + subsystem periodic()
            follower.update();                      // drives the robot along the current path
            if (!tipDecided) tip.update();          // camera only until the tip decision (then it is closed)
            PoseStore.track(follower, isStopRequested());   // last good pose (not the junk one of the STOP loop)
            if (!isStopRequested()) logRow("RUN");   // the STOP loop reads junk from the hubs: not logged

            telemetry.addData("Step", step + "   leg " + leg);
            telemetry.addData("TIP CAM", "%s   rise %.1f in   tags %s", tip.state(), tip.rise(), tip.seenText());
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
        if (tip != null) tip.close();
        PoseStore.saveAutoEnd(follower);   
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        CommandScheduler.getInstance().reset();
        log.event("STOP, last good pose " + poseText(PoseStore.autoEndPose) + " (saved for TeleOp) | navX glitches ignored: "
                + org.firstinspires.ftc.teamcode.imu.NavxIMU.glitchesIgnored);
        log.close();                               // the writer thread finishes the file by itself
    }

    // ==================== TIP CAMERA ====================

    /** True when the wait for the tip is over: tipped, the time limit, or (camera not usable) the fixed delay. */
    private boolean tipWaitOver() {
        double t = matchTimer.seconds();
        if (!camAtStart || tip.error() != null) return t >= BLUE_DOWN_V2_START_DELAY_S;   // no camera: as V2 LOG
        return tip.isTipped() || t >= TIP_CAM_LATEST_S;
    }

    /** Logs why the wait ended, decides shoot / no shoot, closes the camera. */
    private void decideTip() {
        tipDecided = true;
        double t = matchTimer.seconds();
        String why;
        if (tip.isTipped()) {
            why = "TIPPED -> shoot (" + tip.tippedBy() + ")";
        } else if (!camAtStart || tip.error() != null) {
            why = "camera not usable (" + tip.state() + ") -> fixed delay done -> shoot";
        } else {
            shootPreload = TIP_CAM_SHOOT_IF_NO_TIP;
            why = "NO TIP by " + TIP_CAM_LATEST_S + " s (last rise " + String.format(Locale.US, "%.1f", tip.rise())
                    + " in, tags " + tip.seenText() + ") -> " + (shootPreload ? "shoot anyway" : "NO shot, park");
        }
        final String w = why;
        safe("tip", () -> log.event(String.format(Locale.US, "TIP CAM at %.2f s: %s | camera frames %d, fps %.0f",
                t, w, tip.frames(), tip.fps())));
        tip.close();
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
        log = new RobotLogger("blue_down_half_v2_cam",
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
                // tip camera (until the tip decision)
                RobotLogger.text("tip_state", true), RobotLogger.num("tip_seen", 0, true), RobotLogger.num("tip_rise_in", 1),
                RobotLogger.num("tip_height_in", 1), RobotLogger.num("tip_margin", 0), RobotLogger.num("tip_frames", 0),
                RobotLogger.num("cam_fps", 0));

        log.comment("Blue Down Half Tip Park V2 CAM LOG - alliance BLUE, paths autopaths/bluepaths/sankalp_blue_down_half_tip_park_v2");
        log.comment("legs: to-flower start -> flower (hold 270), flower shot at the flower | park flower -> park (hold 270;"
                + " start -> park if the flower is skipped)");
        log.comment("poses: " + p("START", sankalp_blue_down_half_tip_park_v2.START) + p("FLOWER", sankalp_blue_down_half_tip_park_v2.FLOWER) + p("PARK", sankalp_blue_down_half_tip_park_v2.PARK)
                + p("FLOWER_CONTROL", sankalp_blue_down_half_tip_park_v2.FLOWER_CONTROL)
                + p("FLOWER_PARK_CONTROL", sankalp_blue_down_half_tip_park_v2.FLOWER_PARK_CONTROL));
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
        log.add(tip.state());
        log.add(tip.seen());
        log.add(tip.rise());
        log.add(tip.absHeight());
        log.add(tip.margin());
        log.add(tip.frames());
        log.add((double) tip.fps());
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
