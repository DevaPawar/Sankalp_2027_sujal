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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autopaths.redpaths.sankalp_red_down_half_tip_park_sujal;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.HiveCamSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.util.PoseStore;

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

        // init positions (shooter OFF, flap + servo2 CLOSED, hood HOOD_POS ...), then turret at the shoot pose
        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, RED_DOWN_SUJAL_TURRET_SHOOT)
        ));

        // ==================== INIT LOOP ====================
        while (opModeInInit()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();
            follower.update();

            telemetry.addLine("RED DOWN SUJAL - robot at SHOOT (31.75, 135.75) facing the RED WALL (180), side on the top wall");
            telemetry.addData("Turret / shooter", "%.3f / %.0f ticks/s (RED_DOWN_SUJAL_*)", RED_DOWN_SUJAL_TURRET_SHOOT, RED_DOWN_SUJAL_SHOOTER_VEL);
            telemetry.addData("Start delay", "%.1f s", RED_DOWN_START_DELAY_S);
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
                        new PathCommand(follower, sankalp_red_down_half_tip_park_sujal.shootToPark(), AUTO_PATH_TIMEOUT_S),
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
        PoseStore.autoEndPose = follower.pose();   // the next TeleOp starts from here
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
