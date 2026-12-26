package org.firstinspires.ftc.teamcode.auto.red;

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

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autopaths.redpaths.sankalp_red_up_2_tip_park;
import org.firstinspires.ftc.teamcode.commands.AtPathFraction;
import org.firstinspires.ftc.teamcode.commands.IntakeUntilFullCommand;
import org.firstinspires.ftc.teamcode.commands.PathCommand;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem1;
import org.firstinspires.ftc.teamcode.util.PoseStore;

import java.util.Locale;

/*
 * RED UP - 2 tip + park  (paths: autopaths/redpaths/sankalp_red_up_2_tip_park)
 * Start: bottom-left, (28.75, 8.75) facing 270 (down), 4 pollen preloaded.
 * SHOOT POSE 1 = START -> red UP hive (3 pollen).  SHOOT POSE 2 = SHOOT (28.75, 132.75, 90) -> red DOWN hive (nearest).
 *
 * INIT : init sequence (shooter off, flap CLOSED, servo2 CLOSED, hood HOOD_POS 0.55), turret RED_UP_TURRET_SHOOT1
 * RUN  : 1 shooter ON, wait for speed (max AUTO_SPINUP_TIMEOUT_S), shoot the 4 preloads
 *        2 preload -> garden : flap CLOSED, intake + feeder ON (TeleOp 1 beam rules), ends when all 4 beams
 *                              are broken, else AUTO_GARDEN_INTAKE_S after arriving
 *        3 garden -> shoot   : turret RED_UP_TURRET_SHOOT2, shooter RED_UP_SHOOTER_VEL_SHOOT_POSE_2
 *        4 shoot             : wait for speed, shoot until all beams clear (or SHOT_MAX_S)
 *        5 shoot -> flower   : flap CLOSED, servo2 OPEN (flower deploy down), intake + feeder ON,
 *                              ends when all 4 beams are broken, else AUTO_FLOWER_INTAKE_S after arriving
 *        6 flower -> shoot   : servo2 CLOSE at AUTO_SERVO2_UP_AT (0.5 = halfway)
 *        7 shoot
 *        8 shoot -> park     : everything off
 * Shooter speed: RED_UP_SHOOTER_VEL_SHOOT_POSE_1 / _2 (this auto only; TeleOp keeps SHOOTER_V1_VELOCITY).
 * Find the turret / shooter numbers in TeleOp 4 TEST MODE (GP2 left / right stick click = shoot pose 1 / 2).
 * The end pose is saved for the next TeleOp (PoseStore).
 */
@Autonomous(name = "Red Up 2 Tip Park", group = "Red", preselectTeleOp = "Simple TeleOp 1 (Cycles, hub PIDF)")
@Disabled
@Deprecated
public class sankalp_red_up_2_tip_park_auto extends LinearOpMode {

    private RobotHardware robot;
    private IntakeSubsystem intakeSS;
    private ShooterSubsystem1 shooterSS;
    private Follower follower;

    private String step = "INIT";
    private final ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // reset ONCE, before the subsystems are made (SubsystemBase registers itself)
        CommandScheduler.getInstance().reset();

        robot = RobotHardware.getInstance();
        robot.init(hardwareMap);   // bulk caching MANUAL -> clearBulkCache() every loop
        RobotHardware.setAlliance(RobotHardware.Alliance.RED);

        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem1(robot);
        shooterSS.velocityOverride = RED_UP_SHOOTER_VEL_SHOOT_POSE_1;

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, sankalp_red_up_2_tip_park.START);
        follower.update();

        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, RED_UP_TURRET_SHOOT1)));

        // ==================== INIT LOOP ====================
        while (opModeInInit()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();
            follower.update();

            telemetry.addLine("RED UP 2 TIP PARK - place robot at START (28.75, 8.75) facing DOWN (270)");
            telemetry.addData("Turret", "%.3f (RED_UP_TURRET_SHOOT1)", RED_UP_TURRET_SHOOT1);
            telemetry.addData("Shooter target 1 / 2", "%.0f / %.0f ticks/s", RED_UP_SHOOTER_VEL_SHOOT_POSE_1, RED_UP_SHOOTER_VEL_SHOOT_POSE_2);
            telemetry.addData("Beams b1-b4", beams() + "   (4 preloads -> all 1)");
            telemetry.addData("Pose", poseText());
            telemetry.update();
        }
        if (isStopRequested()) {
            cleanUp();
            return;
        }

        // START pressed: set the start pose again, so a bump while waiting in INIT does not matter
        SafePose.set(hardwareMap, follower, sankalp_red_up_2_tip_park.START);

        // ==================== RUN ====================
        matchTimer.reset();
        shooterSS.velocityOverride = RED_UP_SHOOTER_VEL_SHOOT_POSE_1;   // pick up a Dashboard change made during init
        CommandScheduler.getInstance().schedule(buildAuto());

        while (opModeIsActive()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();
            follower.update();
            PoseStore.track(follower, isStopRequested());   // last good pose (not the junk one of the STOP loop)

            telemetry.addData("Step", step);
            telemetry.addData("Time", "%.1f s", matchTimer.seconds());
            telemetry.addData("Pose", poseText());
            telemetry.addData("Shooter", "%.0f / %.0f  ready %b", shooterSS.velocity, shooterSS.target, shooterSS.isReadyToShoot());
            telemetry.addData("Beams b1-b4", beams());
            telemetry.addData("Intake / feeder", intakeSS.intake + " / " + intakeSS.feeder);
            telemetry.addData("Flap / servo2", shooterSS.flap + " / " + shooterSS.servo2);
            telemetry.update();
        }

        cleanUp();
    }

    // ==================== THE AUTO ====================

    private Command buildAuto() {
        PathCommand toGarden = new PathCommand(follower, sankalp_red_up_2_tip_park.preloadToGarden(), AUTO_PATH_TIMEOUT_S);
        PathCommand gardenToShoot = new PathCommand(follower, sankalp_red_up_2_tip_park.gardenToShoot(), AUTO_LONG_PATH_TIMEOUT_S);
        PathCommand toFlower = new PathCommand(follower, sankalp_red_up_2_tip_park.shootToFlower(), AUTO_PATH_TIMEOUT_S);
        PathCommand flowerToShoot = new PathCommand(follower, sankalp_red_up_2_tip_park.flowerToShoot(), AUTO_PATH_TIMEOUT_S);
        PathCommand toPark = new PathCommand(follower, sankalp_red_up_2_tip_park.shootToPark(), AUTO_PATH_TIMEOUT_S);

        return new SequentialCommandGroup(
                // 1. preloads at SHOOT POSE 1 (= START) -> red UP hive
                step("1 spin up + shoot preloads"),
                spinUp(shooterSS),
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),

                // 2. garden intake (flap CLOSED so garden pollen can't go straight into the shooter)
                step("2 preload -> garden, intake"),
                flapClose(shooterSS),
                new ParallelCommandGroup(
                        toGarden,
                        new IntakeUntilFullCommand(robot, intakeSS, toGarden::done, AUTO_GARDEN_INTAKE_S)),

                // 3 + 4. shoot the garden pollen at SHOOT POSE 2 -> red DOWN hive
                step("3 garden -> shoot"),
                turret(robot, RED_UP_TURRET_SHOOT2),
                shooterSS.velocityCommand(RED_UP_SHOOTER_VEL_SHOOT_POSE_2),
                gardenToShoot,
                step("4 shoot garden pollen"),
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),

                // 5. flower intake (deploy down = servo2 OPEN)
                step("5 shoot -> flower, intake"),
                flapClose(shooterSS),
                servo2Down(shooterSS),
                new ParallelCommandGroup(
                        toFlower,
                        new IntakeUntilFullCommand(robot, intakeSS, toFlower::done, AUTO_FLOWER_INTAKE_S)),

                // 6 + 7. back to shoot, deploy up halfway (or when the path ends early / times out)
                step("6 flower -> shoot"),
                new ParallelCommandGroup(
                        flowerToShoot,
                        new SequentialCommandGroup(
                                new ParallelRaceGroup(
                                        new AtPathFraction(follower, AUTO_SERVO2_UP_AT),
                                        new WaitUntilCommand(flowerToShoot::done)),
                                servo2Up(shooterSS))),
                step("7 shoot flower pollen"),
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),

                // 8. park
                step("8 shoot -> park"),
                new ParallelCommandGroup(
                        stopAll(intakeSS, shooterSS),
                        toPark),
                step("DONE")
        );
    }

    private Command step(String name) {
        return new InstantCommand(() -> step = name);
    }

    // ==================== HELPERS ====================

    private void cleanUp() {
        PoseStore.saveAutoEnd(follower);      // the next TeleOp starts from here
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
