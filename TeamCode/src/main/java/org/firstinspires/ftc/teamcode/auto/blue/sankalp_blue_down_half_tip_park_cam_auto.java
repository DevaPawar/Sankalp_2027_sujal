package org.firstinspires.ftc.teamcode.auto.blue;

import org.firstinspires.ftc.teamcode.hardware.SafePose;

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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autopaths.bluepaths.sankalp_blue_down_half_tip_park;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.HiveCamSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.util.PoseStore;

import java.util.Locale;

/*
 * BLUE DOWN - half tip + HIVE CAM: WAIT until our BLUE DOWN CELL has TIPPED UP (partner scoring), then shoot
 * the preloads, park.  Copy of sankalp_blue_down_half_tip_park_auto + subsystems/HiveCamSubsystem.
 * Camera: USB webcam "Webcam 1" zip-tied on the turret (turret points at the CELL from INIT), numbers GlobalsAuto CAM_*.
 *   tipped = a BLUE DOWN CELL tag (38-41) seen at least CAM_TIP_HEIGHT_IN above the tiles.
 *   No tip by CAM_LATEST_SHOOT_S after START -> shoot anyway (CAM_SHOOT_IF_NO_TIP true) or just park.
 * Paths: autopaths/bluepaths/sankalp_blue_down_half_tip_park
 *
 * Start = shoot pose (112.75, 8.75, 270): bottom-right, front against the bottom wall, robot centre 28.75 in from the blue wall.
 * Shots go to the blue DOWN hive (nearest) with the blue up SHOOT POSE 2 numbers (same spot):
 *   turret BLUE_UP_TURRET_SHOOT2, shooter BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2  (TeleOp 4 shoot pose buttons are RED only - blue: use the TEST MODE FOR AUTO line).
 *
 * HOW TO READ THE LIST (FTCLib):
 *   SequentialCommandGroup(a, b, c)  -> a, then b, then c
 *   ParallelCommandGroup(a, b)       -> a and b together, finished when BOTH are finished
 * PATHS: new PathCommand(follower, P.somePath(), timeoutS [, speed 0..1 = max speed for that path])
 */
@Autonomous(name = "Blue Down Half Tip Park CAM", group = "Blue", preselectTeleOp = "Simple TeleOp 1 (Cycles, hub PIDF)")
@Disabled
public class sankalp_blue_down_half_tip_park_cam_auto extends LinearOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    private IntakeSubsystem intakeSS;
    private ShooterSubsystem1 shooterSS;
    public Follower follower;
    private HiveCamSubsystem cam;                       // is our DOWN CELL tipped up?
    private final ElapsedTime matchTimer = new ElapsedTime();   // seconds since START

    private String step = "INIT";

    @Override
    public void runOpMode() {

        // ==================== SETUP (once, at INIT) ====================
        CommandScheduler.getInstance().reset();   // ONCE, before the subsystems are made

        robot.init(hardwareMap);
        RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);
        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem1(robot);
        cam = new HiveCamSubsystem(hardwareMap, HiveCamSubsystem.BLUE_DOWN_TAGS);   // camera starts streaming now
        shooterSS.velocityOverride = BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2;

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, sankalp_blue_down_half_tip_park.START);
        follower.update();

        // init positions (shooter OFF, flap + servo2 CLOSED, hood HOOD_POS ...), then turret at the shoot pose
        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, BLUE_UP_TURRET_SHOOT2)
        ));

        // ==================== INIT LOOP ====================
        while (opModeInInit()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();
            follower.update();

            telemetry.addLine("BLUE DOWN HALF TIP - robot at SHOOT (112.75, 8.75) facing DOWN (270)");
            telemetry.addData("Turret / shooter", "%.3f / %.0f ticks/s (BLUE_UP_*_SHOOT2 / _VEL_SHOOT_POSE_2)", BLUE_UP_TURRET_SHOOT2, BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2);
            telemetry.addData("Start delay", "%.1f s", BLUE_DOWN_START_DELAY_S);
            telemetry.addData("Beams b1-b4", beams() + "   (4 preloads -> 1111)");
            telemetry.addData("Hive cam", cam.statusText());
            telemetry.addData("Cam tags seen", cam.lastDetections.size());
            telemetry.addData("Pose", poseText());
            telemetry.update();
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        // START pressed: set the start pose again, so a bump while waiting in INIT does not matter
        SafePose.set(hardwareMap, follower, sankalp_blue_down_half_tip_park.START);

        // ==================== THE AUTO ====================
        shooterSS.velocityOverride = BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2;   // pick up a Dashboard change made during INIT

        SequentialCommandGroup auto = new SequentialCommandGroup(

                //ToDo 1. PRELOADS at the shoot pose -> blue DOWN hive
                step("1 start delay"),                                               // shooter stays OFF until the tip
                new WaitCommand((long) (BLUE_DOWN_START_DELAY_S * 1000)),             // 0 = no wait

                //ToDo 2. WAIT until our DOWN CELL has tipped UP (or it is too late: CAM_LATEST_SHOOT_S after START)
                step("2 waiting for hive tip"),
                new WaitUntilCommand(() -> cam.tipped() || matchTimer.seconds() >= CAM_LATEST_SHOOT_S),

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
                        new PathCommand(follower, sankalp_blue_down_half_tip_park.shootToPark(), AUTO_PATH_TIMEOUT_S),
                        stopAll(intakeSS, shooterSS)
                ),
                step("DONE")
        );

        matchTimer.reset();
        CommandScheduler.getInstance().schedule(auto);

        // ==================== RUN LOOP ====================
        while (opModeIsActive()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();
            follower.update();
            PoseStore.track(follower, isStopRequested());   // last good pose (not the junk one of the STOP loop)

            telemetry.addData("Step", step);
            telemetry.addData("Time", "%.1f s  (stop waiting for tip at %.1f s)", matchTimer.seconds(), CAM_LATEST_SHOOT_S);
            telemetry.addData("Hive cam", cam.statusText());
            telemetry.addData("Pose", poseText());
            telemetry.addData("Shooter", "%.0f / %.0f  ready %b", shooterSS.velocity, shooterSS.target, shooterSS.isReadyToShoot());
            telemetry.addData("Beams b1-b4", beams());
            telemetry.addData("Intake / feeder", intakeSS.intake + " / " + intakeSS.feeder);
            telemetry.addData("Flap / servo2", shooterSS.flap + " / " + shooterSS.servo2);
            telemetry.update();
        }

        stopEverything();
    }

    // ==================== HELPERS ====================

    private InstantCommand step(String name) {
        return new InstantCommand(() -> step = name);
    }

    private void stopEverything() {
        PoseStore.saveAutoEnd(follower);      // the next TeleOp starts from here
        cam.close();                               // camera off
        intakeSS.stop();
        shooterSS.stop();
        follower.stop();
        CommandScheduler.getInstance().reset();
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
