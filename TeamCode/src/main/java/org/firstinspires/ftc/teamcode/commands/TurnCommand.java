package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Turns the robot ON THE SPOT to the heading of a target pose (no driving), using the follower's hold.
 *
 *   new TurnCommand(follower, pose, 3.0, 2.0)   turn to pose's heading, done within 3 deg (and nearly stopped
 *                                               turning), or after 2 s
 *
 * The follower holds the target pose (its x, y AND heading), so the robot also stays on that point.
 * Direction = the shorter way. For a 180 deg turn give 89.9 / 90.1 style headings to pick the direction.
 * Turn speed comes from the hold controller (Constants: holdPointHeadingScaling).
 * Ends still holding the target pose. follower.update() must be called every loop by the OpMode.
 */
public class TurnCommand extends CommandBase {

    private static final double STOPPED_TURN_DEG_S = 10.0;   // "nearly stopped turning"

    private final Follower follower;
    private final Pose target;
    private final double toleranceRad;
    private final double timeoutSeconds;
    private final ElapsedTime timer = new ElapsedTime();

    public TurnCommand(Follower follower, Pose target, double toleranceDeg, double timeoutSeconds) {
        this.follower = follower;
        this.target = target;
        this.toleranceRad = Math.toRadians(toleranceDeg);
        this.timeoutSeconds = timeoutSeconds;
    }

    @Override
    public void initialize() {
        timer.reset();
        follower.hold(target);
    }

    @Override
    public boolean isFinished() {
        double error = Math.abs(Angle.normalizeSigned(target.heading() - follower.pose().heading()));
        double turnRate = Math.abs(Math.toDegrees(follower.twist().omega));
        return (error < toleranceRad && turnRate < STOPPED_TURN_DEG_S) || timer.seconds() >= timeoutSeconds;
    }

    @Override
    public void end(boolean interrupted) {
        follower.hold(target);   // keep holding the turned pose
    }
}
