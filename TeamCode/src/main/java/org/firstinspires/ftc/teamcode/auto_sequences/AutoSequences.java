package org.firstinspires.ftc.teamcode.auto_sequences;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.AUTO_SHOOT_EXTRA_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.CLEAR_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.SHOT_MAX_S;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.commands.WaitForSensorCommand;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem.FEEDER;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem.INTAKE;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.FLAP;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.SERVO2;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.SHOOTER;

/*
 * Auto building blocks (ported from Sankalp_2026 simple1/sequence/AutoSequences). Same beam rules as TeleOp 1:
 *   intake : see commands/IntakeUntilFullCommand (flap must be CLOSED first)
 *   shoot  : flap OPEN, FEED_DELAY_S later intake + feeder SLOW,
 *            done when b1-b4 are all clear for CLEAR_S (or SHOT_MAX_S),
 *            then AUTO_SHOOT_EXTRA_S more (flap open, still feeding: a stuck last pollen gets pushed out)
 *            -> both OFF, flap CLOSED
 * The flywheel stays ON after a shot (ready for the next one). Every call makes NEW commands
 * (an FTCLib command can't be in two groups).
 */
public class AutoSequences {

    // ==================== BEAMS ====================

    public static boolean allBroken(RobotHardware robot) {
        return robot.isB1Broken() && robot.isB2Broken() && robot.isB3Broken() && robot.isB4Broken();
    }

    public static boolean allClear(RobotHardware robot) {
        return !robot.isB1Broken() && !robot.isB2Broken() && !robot.isB3Broken() && !robot.isB4Broken();
    }

    // ==================== SHOOTER / TURRET ====================

    public static Command spinUp(ShooterSubsystem shooterSS) {
        return shooterSS.SHOOTERCommand(SHOOTER.ON);
    }

    /** Wait until the flywheel is within SHOOTER_READY_TOL of its target, at most timeoutS. */
    public static Command waitForSpeed(ShooterSubsystem shooterSS, double timeoutS) {
        return new WaitForSensorCommand(() -> shooterSS.isReadyToShoot(), (long) (timeoutS * 1000));
    }

    /** Same, but "at speed" = within tol.getAsDouble() of the target (read live, e.g. RED_UP_V4_SHOT2_READY_TOL). */
    public static Command waitForSpeed(ShooterSubsystem shooterSS, double timeoutS, java.util.function.DoubleSupplier tol) {
        return new WaitForSensorCommand(() -> shooterSS.isReadyToShoot(tol.getAsDouble()), (long) (timeoutS * 1000));
    }

    /** Both turret servos to a fixed position (same map as every TeleOp: 0.1 = left 90, 0.5 = back, 0.9 = right 90). */
    public static Command turret(RobotHardware robot, double position) {
        return new InstantCommand(() -> robot.setTurret(position));
    }

    // ==================== INTAKE ====================

    public static Command flapClose(ShooterSubsystem shooterSS) {
        return shooterSS.FLAPCommand(FLAP.CLOSE);
    }

    public static Command intakeOff(IntakeSubsystem intakeSS) {
        return new ParallelCommandGroup(
                intakeSS.INTAKECommand(INTAKE.OFF),
                intakeSS.FEEDERCommand(FEEDER.OFF)
        );
    }

    // ==================== SHOOT ====================

    /** Shoot everything inside (the shooter must already be ON). */
    public static Command shootAll(RobotHardware robot, IntakeSubsystem intakeSS, ShooterSubsystem shooterSS) {
        return new SequentialCommandGroup(
                shooterSS.FLAPCommand(FLAP.OPEN),
                new WaitCommand((long) (FEED_DELAY_S * 1000)),
                new ParallelCommandGroup(
                        intakeSS.INTAKECommand(INTAKE.SLOW),
                        intakeSS.FEEDERCommand(FEEDER.SLOW)
                ),
                new WaitForSensorCommand(() -> allClear(robot),
                        (long) (SHOT_MAX_S * 1000), (long) (CLEAR_S * 1000)),
                new WaitCommand((long) (AUTO_SHOOT_EXTRA_S * 1000)),   // last pollen out of the dead spot
                intakeOff(intakeSS),
                shooterSS.FLAPCommand(FLAP.CLOSE)
        );
    }

    /** Wait for speed (at most spinUpS), then shoot everything. */
    public static Command speedThenShoot(RobotHardware robot, IntakeSubsystem intakeSS,
                                         ShooterSubsystem shooterSS, double spinUpS) {
        return new SequentialCommandGroup(
                waitForSpeed(shooterSS, spinUpS),
                shootAll(robot, intakeSS, shooterSS)
        );
    }

    /** Wait for speed within its own tolerance (at most spinUpS), then shoot everything. */
    public static Command speedThenShoot(RobotHardware robot, IntakeSubsystem intakeSS, ShooterSubsystem shooterSS,
                                         double spinUpS, java.util.function.DoubleSupplier readyTol) {
        return new SequentialCommandGroup(
                waitForSpeed(shooterSS, spinUpS, readyTol),
                shootAll(robot, intakeSS, shooterSS)
        );
    }

    // ==================== SERVO2 (flower deploy) / EVERYTHING ====================

    /** Flower deploy DOWN = SERVO2 OPEN. */
    public static Command servo2Down(ShooterSubsystem shooterSS) {
        return shooterSS.SERVO2Command(SERVO2.OPEN);
    }

    /** Flower deploy UP = SERVO2 CLOSE. */
    public static Command servo2Up(ShooterSubsystem shooterSS) {
        return shooterSS.SERVO2Command(SERVO2.CLOSE);
    }

    /** Shooter OFF, intake + feeder OFF, flap CLOSED, servo2 up. */
    /** Like stopAll, but servo2 (flower deploy) stays where it is - put it up later (e.g. part way into the park path). */
    public static Command stopAllKeepServo2(IntakeSubsystem intakeSS, ShooterSubsystem shooterSS) {
        return new ParallelCommandGroup(
                shooterSS.SHOOTERCommand(SHOOTER.OFF),
                intakeOff(intakeSS),
                shooterSS.FLAPCommand(FLAP.CLOSE)
        );
    }

    public static Command stopAll(IntakeSubsystem intakeSS, ShooterSubsystem shooterSS) {
        return new ParallelCommandGroup(
                shooterSS.SHOOTERCommand(SHOOTER.OFF),
                intakeOff(intakeSS),
                shooterSS.FLAPCommand(FLAP.CLOSE),
                shooterSS.SERVO2Command(SERVO2.CLOSE)
        );
    }
}
