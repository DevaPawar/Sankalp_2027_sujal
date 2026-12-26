package org.firstinspires.ftc.teamcode.auto.blue;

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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autopaths.bluepaths.sankalp_blue_up_2_tip_park;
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
 * BLUE UP - 2 tip + park (template style like red V2: ONE command list, read it top to bottom).
 * = auto/red/sankalp_red_up_2_tip_park_autoV2 on the blue side (paths turned 180 deg around the field centre).
 *
 * HOW TO READ THE LIST (FTCLib):
 *   SequentialCommandGroup(a, b, c)  -> a, then b, then c (each waits for the one before to finish)
 *   ParallelCommandGroup(a, b)       -> a and b at the same time, finished when BOTH are finished
 *   ParallelRaceGroup(a, b)          -> a and b at the same time, finished when EITHER one finishes
 *   InstantCommand / xxxCommand(...)  -> does one thing (servo, motor state) and is finished at once
 *
 * PATHS: new PathCommand(follower, P.somePath(), timeoutS [, speed 0..1])
 *   ends at the end of the path (or after timeoutS = robot stuck), then the robot HOLDS that pose.
 *   4th argument = max speed for that path only (Pedro v3 built-in maxPathSpeed), e.g. 0.6 = 60 %.
 *
 * SHOOT POSE 1 = START (112.75, 132.75, 90) -> blue UP hive.   SHOOT POSE 2 = SHOOT (112.75, 8.75, 270) -> blue DOWN hive.
 * Numbers: GlobalsAuto (BLUE_UP_*, AUTO_*) + GlobalsTeleOp (beam timings, servo positions).
 * Find turret / shooter numbers in Simple TeleOp 4 TEST MODE (its shoot pose buttons are RED only for now).
 */
@Autonomous(name = "Blue Up 2 Tip Park", group = "Blue", preselectTeleOp = "Simple TeleOp 1 (Cycles, hub PIDF)")
@Disabled
public class sankalp_blue_up_2_tip_park_auto extends LinearOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    private IntakeSubsystem intakeSS;
    private ShooterSubsystem1 shooterSS;
    public Follower follower;

    private String step = "INIT";   // shown on telemetry, so you can see where the auto is

    @Override
    public void runOpMode() {

        // ==================== SETUP (runs once when INIT is pressed) ====================
        // reset the scheduler ONCE, BEFORE making the subsystems (a subsystem registers itself when it is made;
        // a reset afterwards would unregister it and its periodic() - e.g. the shooter PIDF - would never run)
        CommandScheduler.getInstance().reset();

        robot.init(hardwareMap);                                   // bulk caching MANUAL -> clearBulkCache() every loop
        RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);     // TeleOp + turret hive choice use this
        intakeSS = new IntakeSubsystem(robot);
        shooterSS = new ShooterSubsystem1(robot);
        shooterSS.velocityOverride = BLUE_UP_SHOOTER_VEL_SHOOT_POSE_1;         // this auto's shooter speed (TeleOp keeps its own)

        follower = Constants.create(hardwareMap);
        SafePose.set(hardwareMap, follower, sankalp_blue_up_2_tip_park.START);         // robot must be placed exactly here
        follower.update();

        // init positions: shooter OFF, flap + servo2 CLOSED, hood HOOD_POS, intake OFF ... then turret at shoot pose 1
        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                initSequence(intakeSS, shooterSS),
                turret(robot, BLUE_UP_TURRET_SHOOT1)
        ));

        // ==================== INIT LOOP (until START is pressed) ====================
        while (opModeInInit()) {
            robot.clearBulkCache();                  // fresh sensor readings this loop
            CommandScheduler.getInstance().run();    // runs the init commands above + subsystem periodic()
            follower.update();

            telemetry.addLine("BLUE UP 2 TIP PARK - robot at START (112.75, 132.75) facing UP (90)");
            telemetry.addData("Turret shoot 1 / 2", "%.3f / %.3f", BLUE_UP_TURRET_SHOOT1, BLUE_UP_TURRET_SHOOT2);
            telemetry.addData("Shooter 1 / 2", "%.0f / %.0f ticks/s", BLUE_UP_SHOOTER_VEL_SHOOT_POSE_1, BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2);
            telemetry.addData("Beams b1-b4", beams() + "   (4 preloads -> 1111)");
            telemetry.addData("Pose", poseText());
            telemetry.update();
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        // START pressed: set the start pose again, so a bump while waiting in INIT does not matter
        SafePose.set(hardwareMap, follower, sankalp_blue_up_2_tip_park.START);

        // ==================== THE AUTO (made at START, so Dashboard changes during INIT are used) ====================
        shooterSS.velocityOverride = BLUE_UP_SHOOTER_VEL_SHOOT_POSE_1;

        SequentialCommandGroup auto = new SequentialCommandGroup(

                //ToDo 1. PRELOADS at shoot pose 1 (= START) -> blue UP hive
                step("1 shoot preloads"),
                spinUp(shooterSS),                                                   // flywheel ON
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),   // wait for speed (max 2 s), shoot,
                                                                                     // +AUTO_SHOOT_EXTRA_S, flap CLOSE

                //ToDo 2. PRELOAD -> GARDEN, intake (flap CLOSED: garden pollen must not go straight into the shooter)
                step("2 to garden + intake"),
                flapClose(shooterSS),
                new ParallelCommandGroup(
                        new PathCommand(follower, sankalp_blue_up_2_tip_park.preloadToGarden(), AUTO_PATH_TIMEOUT_S),
//                        new PathCommand(follower, sankalp_blue_up_2_tip_park.preloadToGarden(), AUTO_PATH_TIMEOUT_S, 0.6), // SLOWER: max 60 % speed
                        // intake + feeder ON (TeleOp beam rules), stops when all 4 beams are broken,
                        // else AUTO_GARDEN_INTAKE_S after the robot ARRIVED
                        new IntakeUntilFullCommand(robot, intakeSS, follower, AUTO_GARDEN_INTAKE_S)
                ),

                //ToDo 3. GARDEN -> SHOOT POSE 2, shoot -> blue DOWN hive
                step("3 garden to shoot"),
                new ParallelCommandGroup(
                        new PathCommand(follower, sankalp_blue_up_2_tip_park.gardenToShoot(), AUTO_LONG_PATH_TIMEOUT_S),
                        turret(robot, BLUE_UP_TURRET_SHOOT2),                         // turret ready while driving
                        shooterSS.velocityCommand(BLUE_UP_SHOOTER_VEL_SHOOT_POSE_2)              // shooter speed for shoot pose 2
                ),
                step("4 shoot garden pollen"),
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),

                //ToDo 4. SHOOT -> FLOWER, flower deploy DOWN (servo2 OPEN) + intake
                step("5 to flower + intake"),
                flapClose(shooterSS),
                servo2Down(shooterSS),
                new ParallelCommandGroup(
                        new PathCommand(follower, sankalp_blue_up_2_tip_park.shootToFlower(), AUTO_PATH_TIMEOUT_S),
                        new IntakeUntilFullCommand(robot, intakeSS, follower, AUTO_FLOWER_INTAKE_S)
                ),

                //ToDo 5. FLOWER -> SHOOT POSE 2, deploy UP halfway, shoot -> blue DOWN hive
                step("6 flower to shoot"),
                new ParallelCommandGroup(
                        new PathCommand(follower, sankalp_blue_up_2_tip_park.flowerToShoot(), AUTO_PATH_TIMEOUT_S),
                        new SequentialCommandGroup(
                                new ParallelRaceGroup(                                   // whichever comes first:
                                        new AtPathFraction(follower, AUTO_SERVO2_UP_AT), //   path 50 % done
                                        new WaitUntilCommand(() -> !follower.following())), // path over (timeout)
                                servo2Up(shooterSS)                                      // flower deploy UP
                        )
                ),
                step("7 shoot flower pollen"),
                speedThenShoot(robot, intakeSS, shooterSS, AUTO_SPINUP_TIMEOUT_S),

                //ToDo 6. PARK, everything off
                step("8 park"),
                new ParallelCommandGroup(
                        new PathCommand(follower, sankalp_blue_up_2_tip_park.shootToPark(), AUTO_PATH_TIMEOUT_S),
                        stopAll(intakeSS, shooterSS)
                ),
                step("DONE")
        );

        CommandScheduler.getInstance().schedule(auto);

        // ==================== RUN LOOP ====================
        while (opModeIsActive()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();   // runs the auto list + subsystem periodic()
            follower.update();                      // drives the robot along the current path
            PoseStore.track(follower, isStopRequested());   // last good pose (not the junk one of the STOP loop)

            telemetry.addData("Step", step);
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

    /** Sets the telemetry "Step" text (an InstantCommand, so it can sit in the list). */
    private InstantCommand step(String name) {
        return new InstantCommand(() -> step = name);
    }

    /** STOP pressed: save the pose for TeleOp, everything off. */
    private void stopEverything() {
        PoseStore.saveAutoEnd(follower);   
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
