package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.ALL_BROKEN_S;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem.FEEDER;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem.INTAKE;

import java.util.function.BooleanSupplier;

/*
 * Auto intake, same beam rules as TeleOp 1 (INTAKING / LOADING / FULL):
 *   intake ON, feeder ON - but feeder OFF while b2 AND b3 are broken (pollen waits at the flap)
 *   b1-b4 all broken for ALL_BROKEN_S = FULL -> intake + feeder OFF, command ends
 *
 * Timeout counts from ARRIVING, not from the start:
 *   new IntakeUntilFullCommand(robot, intakeSS, follower, 4.0)      <- next to a PathCommand in a ParallelCommandGroup
 *   -> keeps intaking while driving, then at most 4 s after the path has ended
 *      ("arrived" = the follower is no longer FOLLOWing a path: it switched to HOLD at the end / timeout)
 *   new IntakeUntilFullCommand(robot, intakeSS, pathCmd::done, 4.0) <- same, with a PathCommand variable
 * The flap is NOT touched here (close it before, so pollen can't go straight into the shooter).
 */
public class IntakeUntilFullCommand extends CommandBase {

    private final RobotHardware robot;
    private final IntakeSubsystem intakeSS;
    private final BooleanSupplier arrived;
    private final double afterArriveS;

    private final ElapsedTime allBrokenTimer = new ElapsedTime();
    private final ElapsedTime arriveTimer = new ElapsedTime();
    private boolean allBrokenSeen = false;
    private boolean arrivedSeen = false;
    private boolean full = false;
    private int loops = 0;   // arrival is only checked from the 2nd loop (the path must have started first)

    public IntakeUntilFullCommand(RobotHardware robot, IntakeSubsystem intakeSS,
                                  BooleanSupplier arrived, double afterArriveS) {
        this.robot = robot;
        this.intakeSS = intakeSS;
        this.arrived = arrived;
        this.afterArriveS = afterArriveS;
    }

    /** "Arrived" = the follower has stopped following a path (the PathCommand next to this one ended). */
    public IntakeUntilFullCommand(RobotHardware robot, IntakeSubsystem intakeSS,
                                  Follower follower, double afterArriveS) {
        this(robot, intakeSS, () -> !follower.following(), afterArriveS);
    }

    @Override
    public void initialize() {
        allBrokenSeen = false;
        arrivedSeen = false;
        full = false;
        loops = 0;
        intakeSS.updateState(INTAKE.ON);
        intakeSS.updateState(FEEDER.ON);
    }

    @Override
    public void execute() {
        boolean b2 = robot.isB2Broken(), b3 = robot.isB3Broken();
        boolean all = robot.isB1Broken() && b2 && b3 && robot.isB4Broken();

        // FULL: all 4 beams broken for ALL_BROKEN_S
        if (all) {
            if (!allBrokenSeen) {
                allBrokenSeen = true;
                allBrokenTimer.reset();
            } else if (allBrokenTimer.seconds() >= ALL_BROKEN_S) {
                full = true;
            }
        } else {
            allBrokenSeen = false;
        }

        // feeder rule (only write when it changes)
        FEEDER want = (b2 && b3) ? FEEDER.OFF : FEEDER.ON;
        if (intakeSS.feeder != want) intakeSS.updateState(want);

        // arrival -> start the timeout
        loops++;
        if (!arrivedSeen && loops >= 2 && arrived.getAsBoolean()) {
            arrivedSeen = true;
            arriveTimer.reset();
        }
    }

    @Override
    public boolean isFinished() {
        return full || (arrivedSeen && arriveTimer.seconds() >= afterArriveS);
    }

    @Override
    public void end(boolean interrupted) {
        intakeSS.updateState(INTAKE.OFF);
        intakeSS.updateState(FEEDER.OFF);
    }

    /** True when it ended because all 4 beams were broken (for telemetry). */
    public boolean wasFull() {
        return full;
    }
}
