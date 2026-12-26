package org.firstinspires.ftc.teamcode.sujal;

import org.firstinspires.ftc.teamcode.hardware.SafePose;

import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.flapClose;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.servo2Down;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.servo2Up;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.speedThenShoot;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.spinUp;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.stopAll;
import static org.firstinspires.ftc.teamcode.auto_sequences.AutoSequences.turret;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;
import static org.firstinspires.ftc.teamcode.tele_sequences.InitSequence.initSequence;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autopaths.redpaths.sankalp_red_up_2_tip_park_sujal;
import org.firstinspires.ftc.teamcode.commands.AtPathFraction;
import org.firstinspires.ftc.teamcode.commands.IntakeUntilFullCommand;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.hardware.GlobalsAuto;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.util.PoseStore;

import java.util.Locale;

/*
 * RED UP - 2 tip + park, SUJAL.  Paths: autopaths/redpaths/sankalp_red_up_2_tip_park_sujal
 * (from sankalp_red_up_2_tip_park.pp_2.json, 2026-12-25). Same command list as "Red Up 2 Tip Park V2 LOG"
 * (and V2): only the paths and the shoot pose 1 numbers are different. Run log ON, no camera.
 *
 * START (40.75, 8.75) facing DOWN (270), front on the bottom wall = SHOOT POSE 1 -> red UP hive.
 * SHOOT POSE 2 = SHOOT (28.75, 132.75, 90) -> red DOWN hive (same pose + numbers as the red up V2 auto).
 *
 * RUN LOG (sujal/RobotLogger): every run -> Control Hub /sdcard/FIRST/robotlogs/red_up_2_tip_sujal_<date_time>.csv
 *   written on its own thread (no loop time), only values the loop already has (no extra hub reads).
 *   INIT: all GlobalsAuto + GlobalsTeleOp values, a sample every INIT_LOG_MS.  RUN: a sample EVERY loop.
 *   E lines: every change, START with the numbers used, every path (arrived / TIMED OUT + pose),
 *   every intake (FULL / timed out + beams), STOP. Summary (min / mean / max per column) at the bottom.
 *
 * HOW TO READ THE LIST (FTCLib):
 *   SequentialCommandGroup(a, b, c)  -> a, then b, then c (each waits for the one before to finish)
 *   ParallelCommandGroup(a, b)       -> a and b at the same time, finished when BOTH are finished
 *   ParallelRaceGroup(a, b)          -> a and b at the same time, finished when EITHER one finishes
 *   InstantCommand / xxxCommand(...)  -> does one thing (servo, motor state) and is finished at once
 *
 * PATHS: new PathCommand(follower, P.somePath(), timeoutS [, speed 0..1])
 *   ends at the end of the path (or after timeoutS = robot stuck), then the robot HOLDS that pose.
 *   4th argument = max speed for that path only, e.g. 0.6 = 60 % (use it for the first path tests).
 *
 * Numbers: GlobalsAuto RED_UP_SUJAL_* (shoot pose 1), RED_UP_*_SHOOT2 / _POSE_2 (shoot pose 2), AUTO_* (timeouts)
 *   + GlobalsTeleOp (beam timings, servo positions).
 *   RED_UP_SUJAL_TURRET_SHOOT1 is COMPUTED and the shooter speed is a start value: measure both in
 *   Simple TeleOp 4 TEST MODE on this START, without the shoot pose buttons.
 */
@Disabled
@Autonomous(name = "Red Up 2 Tip Park (Sujal)", group = "Red", preselectTeleOp = "Simple TeleOp 1 (Cycles, hub PIDF)")
public class sankalp_red_up_2_tip_park_sujal_auto extends LinearOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    private IntakeSubsystem intakeSS;
    private ShooterSubsystem1 shooterSS;
    public Follower follower;

    private String step = "INIT";   // shown on telemetry, so you can see where the auto is

    // ---- run log ----
    private static final double INIT_LOG_MS = 100;   // INIT: one sample this often (RUN: every loop)
    private RobotLogger log;
    private final ElapsedTime matchTimer = new ElapsedTime();   // seconds since START
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime initLogTimer = new ElapsedTime();
    private double loopMs = 0;
    private PathCommand toGarden, gardenToShoot, toFlower, flowerToShoot, toPark;   // for the result lines
    private IntakeUntilFullCommand gardenIntake, flowerIntake;

    @Override
    public void runOpMode() {

        // ==================== SETUP (runs once when INIT is pressed) ====================
        // reset the scheduler ONCE, BEFORE making the subsystems (a subsystem registers itself when it is made;
        // a reset afterwards would unregister it and its periodic() - e.g. the shooter PIDF - would never run)
        CommandScheduler.getInstance().reset();

        robot.init(hardwareMap);                                   // bulk caching MANUAL -> clearBulkCache() every loop
        RobotHardware.setAlliance(RobotHardware.Alliance.RED);     // TeleOp + turret hive choice use this
        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem1(robot);
        shooterSS.velocityOverride = RED_UP_SUJAL_SHOOTER_VEL_SHOOT_POSE_1;         // this auto's shooter speed (TeleOp keeps its own)

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, sankalp_red_up_2_tip_park_sujal.START);         // robot must be placed exactly here
        follower.update();
        startLog();

        // init positions: shooter OFF, flap + servo2 CLOSED, hood HOOD_POS, intake OFF ... then turret at shoot pose 1
        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, RED_UP_SUJAL_TURRET_SHOOT1)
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

            telemetry.addLine("RED UP 2 TIP PARK SUJAL - robot at START (40.75, 8.75) facing DOWN (270)");
            telemetry.addData("Turret shoot 1 / 2", "%.3f / %.3f", RED_UP_SUJAL_TURRET_SHOOT1, RED_UP_TURRET_SHOOT2);
            telemetry.addData("Shooter 1 / 2", "%.0f / %.0f ticks/s", RED_UP_SUJAL_SHOOTER_VEL_SHOOT_POSE_1, RED_UP_SHOOTER_VEL_SHOOT_POSE_2);
            telemetry.addData("Beams b1-b4", beams() + "   (4 preloads -> 1111)");
            telemetry.addData("Pose", poseText());
            telemetry.addData("Log", log.status());
            telemetry.update();
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        // START pressed: set the start pose again, so a bump while waiting in INIT does not matter
        SafePose.set(hardwareMap, follower, sankalp_red_up_2_tip_park_sujal.START);

        // ==================== THE AUTO (made at START, so Dashboard changes during INIT are used) ====================
        shooterSS.velocityOverride = RED_UP_SUJAL_SHOOTER_VEL_SHOOT_POSE_1;

        SequentialCommandGroup auto = new SequentialCommandGroup(

                //ToDo 1. PRELOADS at shoot pose 1 (= START) -> red UP hive
                step("1 shoot preloads"),
                spinUp(shooterSS),                                                   // flywheel ON
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),   // wait for speed (max 2 s), shoot,
                                                                                     // +AUTO_SHOOT_EXTRA_S, flap CLOSE

                //ToDo 2. PRELOAD -> GARDEN, intake (flap CLOSED: garden pollen must not go straight into the shooter)
                step("2 to garden + intake"),
                flapClose(shooterSS),
                new ParallelCommandGroup(
                        toGarden = new PathCommand(follower, sankalp_red_up_2_tip_park_sujal.preloadToGarden(), AUTO_PATH_TIMEOUT_S),
//                        new PathCommand(follower, sankalp_red_up_2_tip_park_sujal.preloadToGarden(), AUTO_PATH_TIMEOUT_S, 0.6), // SLOWER: max 60 % speed
                        // intake + feeder ON (TeleOp beam rules), stops when all 4 beams are broken,
                        // else AUTO_GARDEN_INTAKE_S after the robot ARRIVED
                        gardenIntake = new IntakeUntilFullCommand(robot, intakeSS, follower, AUTO_GARDEN_INTAKE_S)
                ),

                //ToDo 3. GARDEN -> SHOOT POSE 2 (turning 270 -> 89.9 the whole way), shoot -> red DOWN hive
                step("3 garden to shoot", () -> {
                    logPath("PATH preload -> garden", toGarden);
                    logIntake("INTAKE garden", gardenIntake);
                }),
                new ParallelCommandGroup(
                        gardenToShoot = new PathCommand(follower, sankalp_red_up_2_tip_park_sujal.gardenToShoot(), AUTO_LONG_PATH_TIMEOUT_S),
                        turret(robot, RED_UP_TURRET_SHOOT2),                         // turret ready while driving
                        shooterSS.velocityCommand(RED_UP_SHOOTER_VEL_SHOOT_POSE_2)              // shooter speed for shoot pose 2
                ),
                step("4 shoot garden pollen", () -> logPath("PATH garden -> shoot", gardenToShoot)),
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),

                //ToDo 4. SHOOT -> FLOWER, flower deploy DOWN (servo2 OPEN) + intake
                step("5 to flower + intake"),
                flapClose(shooterSS),
                servo2Down(shooterSS),
                new ParallelCommandGroup(
                        toFlower = new PathCommand(follower, sankalp_red_up_2_tip_park_sujal.shootToFlower(), AUTO_PATH_TIMEOUT_S),
                        flowerIntake = new IntakeUntilFullCommand(robot, intakeSS, follower, AUTO_FLOWER_INTAKE_S)
                ),

                //ToDo 5. FLOWER -> SHOOT POSE 2, deploy UP halfway, shoot -> red DOWN hive
                step("6 flower to shoot", () -> {
                    logPath("PATH shoot -> flower", toFlower);
                    logIntake("INTAKE flower", flowerIntake);
                }),
                new ParallelCommandGroup(
                        flowerToShoot = new PathCommand(follower, sankalp_red_up_2_tip_park_sujal.flowerToShoot(), AUTO_PATH_TIMEOUT_S),
                        new SequentialCommandGroup(
                                new ParallelRaceGroup(                                   // whichever comes first:
                                        new AtPathFraction(follower, AUTO_SERVO2_UP_AT), //   path 50 % done
                                        new WaitUntilCommand(() -> !follower.following())), // path over (timeout)
                                servo2Up(shooterSS)                                      // flower deploy UP
                        )
                ),
                step("7 shoot flower pollen", () -> logPath("PATH flower -> shoot", flowerToShoot)),
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),

                //ToDo 6. PARK, everything off
                step("8 park"),
                new ParallelCommandGroup(
                        toPark = new PathCommand(follower, sankalp_red_up_2_tip_park_sujal.shootToPark(), AUTO_PATH_TIMEOUT_S),
                        stopAll(intakeSS, shooterSS)
                ),
                step("DONE", () -> logPath("PATH shoot -> park", toPark))
        );

        matchTimer.reset();
        log.start();
        log.event(String.format(Locale.US, "used: turret 1 / 2 %.3f / %.3f, shooter 1 / 2 %.0f / %.0f, spin-up timeout %.1f s,"
                        + " path timeout %.1f / long %.1f s, garden / flower intake %.1f / %.1f s, servo2 up at %.2f",
                RED_UP_SUJAL_TURRET_SHOOT1, RED_UP_TURRET_SHOOT2, RED_UP_SUJAL_SHOOTER_VEL_SHOOT_POSE_1, RED_UP_SHOOTER_VEL_SHOOT_POSE_2,
                AUTO_SPINUP_TIMEOUT_S, AUTO_PATH_TIMEOUT_S, AUTO_LONG_PATH_TIMEOUT_S, AUTO_GARDEN_INTAKE_S,
                AUTO_FLOWER_INTAKE_S, AUTO_SERVO2_UP_AT));
        CommandScheduler.getInstance().schedule(auto);

        // ==================== RUN LOOP ====================
        while (opModeIsActive()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();   // runs the auto list + subsystem periodic()
            follower.update();                      // drives the robot along the current path
            PoseStore.track(follower, isStopRequested());   // last good pose (not the junk one of the STOP loop)
            logRow("RUN");

            telemetry.addData("Step", step);
            telemetry.addData("Pose", poseText());
            telemetry.addData("Shooter", "%.0f / %.0f  ready %b", shooterSS.velocity, shooterSS.target, shooterSS.isReadyToShoot());
            telemetry.addData("Beams b1-b4", beams());
            telemetry.addData("Intake / feeder", intakeSS.intake + " / " + intakeSS.feeder);
            telemetry.addData("Flap / servo2", shooterSS.flap + " / " + shooterSS.servo2);
            telemetry.addData("Time / loop", "%.1f s / %.1f ms", matchTimer.seconds(), loopMs);
            telemetry.addData("Log", log.status());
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
        log.event("STOP, pose " + poseText());
        log.close();                               // the writer thread finishes the file by itself
    }

    // ==================== RUN LOG ====================

    /** The file, its columns (same order as logRow) and the settings of this run. */
    private void startLog() {
        log = new RobotLogger("red_up_2_tip_sujal",
                RobotLogger.text("phase", true), RobotLogger.num("t_s", 3), RobotLogger.num("loop_ms", 1),
                RobotLogger.text("step", true), RobotLogger.num("batt_v", 2),
                RobotLogger.num("x", 2), RobotLogger.num("y", 2), RobotLogger.num("h_deg", 1),
                RobotLogger.num("speed_ips", 1), RobotLogger.num("turn_dps", 1),
                RobotLogger.flag("following", true), RobotLogger.num("path_done", 2),
                RobotLogger.flag("b1", true), RobotLogger.flag("b2", true), RobotLogger.flag("b3", true), RobotLogger.flag("b4", true),
                RobotLogger.text("intake", true), RobotLogger.num("intake_pwr", 2),
                RobotLogger.text("feeder", true), RobotLogger.num("feeder_pwr", 2),
                RobotLogger.text("flap", true), RobotLogger.text("servo2", true), RobotLogger.num("turret", 3, true),
                RobotLogger.text("shooter", true), RobotLogger.num("sh_target", 0, true), RobotLogger.num("sh_vel", 0),
                RobotLogger.num("sh_v1", 0), RobotLogger.num("sh_v2", 0), RobotLogger.num("sh_err", 0),
                RobotLogger.flag("sh_ready", true), RobotLogger.flag("sh_hub1", true), RobotLogger.flag("sh_hub2", true),
                RobotLogger.flag("sh_runaway1", true), RobotLogger.flag("sh_runaway2", true));

        log.comment("Red Up 2 Tip Park (Sujal) - alliance RED, paths autopaths/redpaths/sankalp_red_up_2_tip_park_sujal");
        log.comment("poses: start (40.75, 8.75, 270) = shoot 1, garden (5.75, 8.75, 270), shoot 2 (28.75, 132.75, 90),"
                + " flower (46.75, 127.75, 90), park (11.75, 120.75, 90)");
        log.comment("units: ms since INIT, t_s since START, poses in / deg, speed in/s, turn deg/s, path_done 0..1,"
                + " flywheel ticks/s, powers -1..1 (intake pulls IN with negative), beams 1 = broken,"
                + " batt_v = hub volts (read every 100 ms)");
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
        log.add(follower.completion());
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
        log.commit();
    }

    /** E line: how a path ended + where the robot is. */
    private void logPath(String name, PathCommand path) {
        log.event(String.format(Locale.US, "%s %s after %.2f s (now %.2f s), pose %s",
                name, path.timedOut() ? "TIMED OUT (stuck?)" : "arrived", path.seconds(), matchTimer.seconds(), poseText()));
    }

    /** E line: how an intake ended + the beams. */
    private void logIntake(String name, IntakeUntilFullCommand intake) {
        log.event(String.format(Locale.US, "%s %s at %.2f s, beams %s",
                name, intake.wasFull() ? "FULL" : "timed out (not full)", matchTimer.seconds(), beams()));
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
