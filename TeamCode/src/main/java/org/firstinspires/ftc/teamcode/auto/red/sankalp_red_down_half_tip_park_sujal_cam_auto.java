package org.firstinspires.ftc.teamcode.auto.red;

import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.speedThenShoot;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.spinUp;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.stopAll;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.turret;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;
import static org.firstinspires.ftc.teamcode.tele_sequences.InitSequence.initSequence;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autopaths.redpaths.sankalp_red_down_half_tip_park_sujal;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.hardware.GlobalsAuto;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.HiveCamSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.util.PoseStore;
import org.firstinspires.ftc.teamcode.util.RobotLogger;

import java.util.Locale;

/*
 * RED DOWN SUJAL - half tip + HIVE CAM (sync with the alliance partner): WAIT until our RED DOWN CELL has
 * TIPPED UP (partner scoring), then shoot the preloads, park.
 * Copy of sankalp_red_down_half_tip_park_cam_auto with the new start / park (sankalp_red_down_half_tip_park_sujal.pp.json).
 * Camera: USB webcam "Webcam 1" zip-tied on the turret (turret points at the CELL from INIT), numbers GlobalsAuto CAM_*.
 *   tipped = a RED DOWN CELL tag (30-33) seen at least CAM_TIP_HEIGHT_IN above the tiles.
 *   No tip by CAM_LATEST_SHOOT_S after START -> shoot anyway (CAM_SHOOT_IF_NO_TIP true) or just park.
 * Paths: autopaths/redpaths/sankalp_red_down_half_tip_park_sujal
 *
 * Start = shoot pose (31.75, 135.75, 180): top-left, robot SIDE against the top wall, FRONT facing the red wall.
 * Shots go to the red DOWN hive (nearest, 55.0 in):
 *   turret RED_DOWN_SUJAL_TURRET_SHOOT, shooter RED_DOWN_SUJAL_SHOOTER_VEL  (GlobalsAuto, Dashboard changes in INIT are used).
 *
 * TIMELINE (after START)
 *   RED_DOWN_START_DELAY_S          shooter OFF, turret already on the hive (camera watching the CELL)
 *   wait for the tip                at most until CAM_LATEST_SHOOT_S after START
 *   spin up                         flywheel ON only now, shoot at speed or after CAM_SPINUP_TIMEOUT_S anyway
 *   shoot                           flap OPEN, FEED_DELAY_S, feed SLOW until b1-b4 clear CLEAR_S (max SHOT_MAX_S),
 *                                   + AUTO_SHOOT_EXTRA_S, then feed OFF, flap CLOSE
 *   park                            path (max AUTO_PATH_TIMEOUT_S) + everything OFF
 *
 * INIT TIP CHECK (Driver Station): live RED DOWN CELL state from the hive cam - NOT SEEN / lowered / confirming /
 *   TIPPED UP, its height vs CAM_TIP_HEIGHT_IN, the lowest + highest height seen in INIT, how often it tipped in INIT.
 *   Tip the hive by hand in INIT to check the camera before the match.
 *
 * RUN LOG (util/RobotLogger): every run -> Control Hub /sdcard/FIRST/robotlogs/red_down_sujal_cam_<date_time>.csv
 *   written on its own thread (no loop time), only values the loop already has (no extra hub reads).
 *   INIT: all GlobalsAuto + GlobalsTeleOp values, a sample every INIT_LOG_MS.  RUN: a sample EVERY loop:
 *   loop time, step, battery, pose + speed, beams, intake / feeder, flap / servo2 / turret, flywheel, hive cam.
 *   E lines for every change (step, beams, flap, shooter, ready, tip ...) + tip result, park result, START / STOP.
 *   Summary (min / mean / max per column, START -> end) at the bottom.
 *
 * HOW TO READ THE LIST (FTCLib):
 *   SequentialCommandGroup(a, b, c)  -> a, then b, then c
 *   ParallelCommandGroup(a, b)       -> a and b together, finished when BOTH are finished
 * PATHS: new PathCommand(follower, P.somePath(), timeoutS [, speed 0..1 = max speed for that path])
 */
@Autonomous(name = "Red Down Half Tip Park CAM (Sujal)", group = "Red", preselectTeleOp = "Simple TeleOp 1 (Cycles, hub PIDF)")
public class sankalp_red_down_half_tip_park_sujal_cam_auto extends LinearOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    private IntakeSubsystem intakeSS;
    private ShooterSubsystem1 shooterSS;
    public Follower follower;
    private HiveCamSubsystem cam;                       // is our DOWN CELL tipped up?
    private final ElapsedTime matchTimer = new ElapsedTime();   // seconds since START

    private String step = "INIT";

    // ---- run log ----
    private static final double INIT_LOG_MS = 100;   // INIT: one sample this often (RUN: every loop)
    private RobotLogger log;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime initLogTimer = new ElapsedTime();
    private double loopMs = 0;
    private PathCommand parkPath;

    // ---- INIT tip check (Driver Station) ----
    private boolean initTipped = false;                                       // last confirmed state in INIT
    private int initTipCount = 0;                                             // lowered -> TIPPED UP in INIT
    private double initMinHeight = Double.NaN, initMaxHeight = Double.NaN;    // CELL heights seen in INIT (in)
    private final ElapsedTime initTipTimer = new ElapsedTime();               // since the last tip change

    @Override
    public void runOpMode() {

        // ==================== SETUP (once, at INIT) ====================
        CommandScheduler.getInstance().reset();   // ONCE, before the subsystems are made

        robot.init(hardwareMap);
        RobotHardware.setAlliance(RobotHardware.Alliance.RED);
        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem1(robot);
        cam = new HiveCamSubsystem(hardwareMap, HiveCamSubsystem.RED_DOWN_TAGS);   // camera starts streaming now
        shooterSS.velocityOverride = RED_DOWN_SUJAL_SHOOTER_VEL;

        follower = Constants.create(hardwareMap);
        follower.setPose(sankalp_red_down_half_tip_park_sujal.START);
        follower.update();
        startLog();

        // init positions (shooter OFF, flap + servo2 CLOSED, hood HOOD_POS ...), then turret at the shoot pose
        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, RED_DOWN_SUJAL_TURRET_SHOOT)
        ));

        // ==================== INIT LOOP ====================
        while (opModeInInit()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();
            follower.update();
            if (initLogTimer.milliseconds() >= INIT_LOG_MS) {
                initLogTimer.reset();
                logRow("INIT");
            }

            updateInitTip();

            telemetry.addLine("RED DOWN SUJAL - robot at SHOOT (31.75, 135.75) facing the RED WALL (180), side on the top wall");
            telemetry.addLine("------------------ HIVE TIP (RED DOWN CELL) ------------------");
            telemetry.addLine(tipHeadline());
            telemetry.addData("Cell height", cam.targetSeen
                    ? String.format(Locale.US, "%.1f in  (tipped at >= %.1f in)  range %.1f in  %s",
                            cam.targetHeight, CAM_TIP_HEIGHT_IN, cam.targetRange, cam.targetLabel)
                    : "-  (cell not in the picture)");
            telemetry.addData("Heights seen in INIT", "lowest %s / highest %s in",
                    heightText(initMinHeight), heightText(initMaxHeight));
            telemetry.addData("Tipped in INIT", "%d time(s), now %s for %.1f s",
                    initTipCount, initTipped ? "TIPPED UP" : "not tipped", initTipTimer.seconds());
            telemetry.addData("Cam tags seen", "%d  (camera %s)", cam.lastDetections.size(), cam.isStreaming() ? "streaming" : "starting ...");
            telemetry.addLine("--------------------------------------------------------------");
            telemetry.addData("Turret / shooter", "%.3f / %.0f ticks/s (RED_DOWN_SUJAL_*)", RED_DOWN_SUJAL_TURRET_SHOOT, RED_DOWN_SUJAL_SHOOTER_VEL);
            telemetry.addData("Start delay", "%.1f s", RED_DOWN_START_DELAY_S);
            telemetry.addData("Beams b1-b4", beams() + "   (4 preloads -> 1111)");
            telemetry.addData("Pose", poseText());
            telemetry.addData("Log", log.status());
            telemetry.update();
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        // ==================== THE AUTO ====================
        shooterSS.velocityOverride = RED_DOWN_SUJAL_SHOOTER_VEL;   // pick up a Dashboard change made during INIT

        SequentialCommandGroup auto = new SequentialCommandGroup(

                //ToDo 1. PRELOADS at the shoot pose -> red DOWN hive
                step("1 start delay"),                                               // shooter stays OFF until the tip
                turret(robot, RED_DOWN_SUJAL_TURRET_SHOOT),                          // Dashboard change made during INIT
                new WaitCommand((long) (RED_DOWN_START_DELAY_S * 1000)),             // 0 = no wait

                //ToDo 2. WAIT until our DOWN CELL has tipped UP (or it is too late: CAM_LATEST_SHOOT_S after START)
                step("2 waiting for hive tip"),
                new WaitUntilCommand(() -> cam.tipped() || matchTimer.seconds() >= CAM_LATEST_SHOOT_S),
                new InstantCommand(() -> log.event(String.format(Locale.US, "%s at %.2f s",
                        cam.tipped() ? "TIP confirmed" : "NO TIP by CAM_LATEST_SHOOT_S", matchTimer.seconds()))),

                //ToDo 3. SHOOT the preloads - if tipped (or no tip but CAM_SHOOT_IF_NO_TIP), else skip
                new ConditionalCommand(
                        new SequentialCommandGroup(                                          // condition TRUE:
                                step("3 spin up + shoot preloads"),
                                spinUp(shooterSS),                                           // flywheel ON only now
                                speedThenShoot(robot, intakeSS, shooterSS, CAM_SPINUP_TIMEOUT_S)), // speed, shoot,
                                                                                             // +AUTO_SHOOT_EXTRA_S, flap CLOSE
                        step("3 no tip - shot skipped"),                                     // condition FALSE
                        () -> cam.tipped() || CAM_SHOOT_IF_NO_TIP),                         // checked when we get here

                //ToDo 4. PARK, everything off
                step("4 park"),
                new ParallelCommandGroup(
                        parkPath = new PathCommand(follower, sankalp_red_down_half_tip_park_sujal.shootToPark(), AUTO_PATH_TIMEOUT_S),
                        stopAll(intakeSS, shooterSS)
                ),
                new InstantCommand(() -> log.event(String.format(Locale.US, "PARK %s at %.2f s, pose %s",
                        parkPath.timedOut() ? "TIMED OUT (stuck?)" : "arrived", matchTimer.seconds(), poseText()))),
                step("DONE")
        );

        matchTimer.reset();
        log.start();
        log.event(String.format(Locale.US, "used: turret %.3f, shooter %.0f, start delay %.1f s, latest shoot %.1f s, shoot if no tip %b",
                RED_DOWN_SUJAL_TURRET_SHOOT, RED_DOWN_SUJAL_SHOOTER_VEL, RED_DOWN_START_DELAY_S, CAM_LATEST_SHOOT_S, CAM_SHOOT_IF_NO_TIP));
        CommandScheduler.getInstance().schedule(auto);

        // ==================== RUN LOOP ====================
        while (opModeIsActive()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();
            follower.update();
            logRow("RUN");

            telemetry.addData("Step", step);
            telemetry.addData("Time", "%.1f s  (stop waiting for tip at %.1f s)", matchTimer.seconds(), CAM_LATEST_SHOOT_S);
            telemetry.addData("Hive cam", cam.statusText());
            telemetry.addData("Pose", poseText());
            telemetry.addData("Shooter", "%.0f / %.0f  ready %b", shooterSS.velocity, shooterSS.target, shooterSS.isReadyToShoot());
            telemetry.addData("Beams b1-b4", beams());
            telemetry.addData("Intake / feeder", intakeSS.intake + " / " + intakeSS.feeder);
            telemetry.addData("Flap / servo2", shooterSS.flap + " / " + shooterSS.servo2);
            telemetry.addData("Loop", "%.1f ms", loopMs);
            telemetry.addData("Log", log.status());
            telemetry.update();
        }

        stopEverything();
    }

    // ==================== HELPERS ====================

    private InstantCommand step(String name) {
        return new InstantCommand(() -> step = name);
    }

    /** INIT: lowest / highest CELL height seen, and each lowered -> TIPPED UP change (also an E line in the log). */
    private void updateInitTip() {
        if (cam.targetSeen) {
            initMinHeight = Double.isNaN(initMinHeight) ? cam.targetHeight : Math.min(initMinHeight, cam.targetHeight);
            initMaxHeight = Double.isNaN(initMaxHeight) ? cam.targetHeight : Math.max(initMaxHeight, cam.targetHeight);
        }
        if (cam.tipped() != initTipped) {
            initTipped = cam.tipped();
            if (initTipped) initTipCount++;
            initTipTimer.reset();
            log.event(initTipped ? "INIT tip: TIPPED UP" : "INIT tip: lowered");
        }
    }

    /** One line for the drivers: what the hive cam says about our RED DOWN CELL right now. */
    private String tipHeadline() {
        if (!cam.isStreaming()) return "CAMERA STARTING ... (wait)";
        if (!cam.targetSeen) return "CELL NOT SEEN - check the turret / camera points at the red DOWN hive";
        if (cam.tipped()) return ">>> TIPPED UP <<<  the auto shoots right after the start delay";
        if (cam.tippedNow) return String.format(Locale.US, "TIPPING? confirming (%.1f s) ...", CAM_TIP_CONFIRM_S);
        return String.format(Locale.US, "LOWERED - not tipped (%.1f in below the tip height), waits for the partner",
                CAM_TIP_HEIGHT_IN - cam.targetHeight);
    }

    private static String heightText(double inches) {
        return Double.isNaN(inches) ? "-" : String.format(Locale.US, "%.1f", inches);
    }

    private void stopEverything() {
        PoseStore.autoEndPose = follower.pose();   // the next TeleOp starts from here
        cam.close();                               // camera off
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        CommandScheduler.getInstance().reset();
        log.event("STOP, pose " + poseText());
        log.close();                               // the writer thread finishes the file by itself
    }

    // ==================== RUN LOG ====================

    /** The file, its columns (same order as logRow) and the settings of this run. */
    private void startLog() {
        log = new RobotLogger("red_down_sujal_cam",
                RobotLogger.text("phase", true), RobotLogger.num("t_s", 3), RobotLogger.num("loop_ms", 1),
                RobotLogger.text("step", true), RobotLogger.num("batt_v", 2),
                RobotLogger.num("x", 2), RobotLogger.num("y", 2), RobotLogger.num("h_deg", 1),
                RobotLogger.num("speed_ips", 1), RobotLogger.num("turn_dps", 1), RobotLogger.flag("following", true),
                RobotLogger.flag("b1", true), RobotLogger.flag("b2", true), RobotLogger.flag("b3", true), RobotLogger.flag("b4", true),
                RobotLogger.text("intake", true), RobotLogger.num("intake_pwr", 2),
                RobotLogger.text("feeder", true), RobotLogger.num("feeder_pwr", 2),
                RobotLogger.text("flap", true), RobotLogger.text("servo2", true), RobotLogger.num("turret", 3, true),
                RobotLogger.text("shooter", true), RobotLogger.num("sh_target", 0), RobotLogger.num("sh_vel", 0),
                RobotLogger.num("sh_v1", 0), RobotLogger.num("sh_v2", 0), RobotLogger.num("sh_err", 0),
                RobotLogger.flag("sh_ready", true), RobotLogger.flag("sh_hub1", true), RobotLogger.flag("sh_hub2", true),
                RobotLogger.flag("sh_runaway1", true), RobotLogger.flag("sh_runaway2", true),
                RobotLogger.flag("cam_seen", true), RobotLogger.flag("cam_tip_now", true), RobotLogger.flag("cam_tipped", true),
                RobotLogger.num("cam_height_in", 1), RobotLogger.num("cam_range_in", 1), RobotLogger.num("cam_tags", 0),
                RobotLogger.text("cam_label", false));

        Pose s = sankalp_red_down_half_tip_park_sujal.START, k = sankalp_red_down_half_tip_park_sujal.PARK;
        log.comment("Red Down Half Tip Park CAM (Sujal) - alliance RED, watching the RED DOWN CELL (tags 30-33)");
        log.comment(String.format(Locale.US, "start = shoot (%.2f, %.2f, %.0f)  park (%.2f, %.2f, %.0f)",
                s.x(), s.y(), Math.toDegrees(s.heading()), k.x(), k.y(), Math.toDegrees(k.heading())));
        log.comment("units: ms since INIT, t_s since START, poses in / deg, speed in/s, turn deg/s, flywheel ticks/s,"
                + " powers -1..1 (intake pulls IN with negative), beams 1 = broken, batt_v = hub volts (read every 100 ms)");
        log.comment("INIT: one sample every " + (int) INIT_LOG_MS + " ms, RUN: every loop. Settings at INIT:");
        log.settings(GlobalsAuto.class);
        log.settings(GlobalsTeleOp.class);
    }

    /** One sample - only values this loop already has (no hub reads). Same order as the columns in startLog(). */
    private void logRow(String phase) {
        Pose p = follower.pose();
        Twist v = follower.twist();
        log.row();
        log.add(phase);
        log.add("RUN".equals(phase) ? matchTimer.seconds() : Double.NaN);
        log.add(loopMs);
        log.add(step);
        log.add(shooterSS.voltage);
        log.add(p.x());
        log.add(p.y());
        log.add(Math.toDegrees(p.heading()));
        log.add(Math.hypot(v.vx, v.vy));
        log.add(Math.toDegrees(v.omega));
        log.add(follower.following());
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
        log.add(cam.targetSeen);
        log.add(cam.tippedNow);
        log.add(cam.tipped());
        log.add(cam.targetHeight);
        log.add(cam.targetRange);
        log.add(cam.lastDetections.size());
        log.add(cam.targetLabel);
        log.commit();
    }

    private String beams() {
        return (robot.isB1Broken() ? "1" : "0") + (robot.isB2Broken() ? "1" : "0")
                + (robot.isB3Broken() ? "1" : "0") + (robot.isB4Broken() ? "1" : "0");
    }

    private String poseText() {
        Pose p = follower.pose();
        return String.format(Locale.US, "x %.1f  y %.1f  h %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
