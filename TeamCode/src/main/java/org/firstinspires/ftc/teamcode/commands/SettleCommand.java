package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Holds a pose and waits until the robot has really STOPPED there (2026-12-26).
 *
 *   new SettleCommand(follower, pose)        hold pose; done when slow + within AUTO_SETTLE_POS_IN / _HEADING_DEG,
 *                                            or after AUTO_SETTLE_MAX_S anyway
 *
 * Why: Pedro calls a path finished when it reaches the end, not when the robot stops. The V3 LOGs showed the
 * robot still doing 27-32 in/s at MID when the turn began, so it slid ~10 in during the turn and overshot the
 * heading; and at the shoot pose the robot was still correcting its heading when the shooting started.
 * Numbers: GlobalsAuto AUTO_SETTLE_* (Dashboard). follower.update() must be called every loop by the OpMode.
 */
public class SettleCommand extends CommandBase {

    private final Follower follower;
    private final Pose target;
    private final ElapsedTime timer = new ElapsedTime();

    public SettleCommand(Follower follower, Pose target) {
        this.follower = follower;
        this.target = target;
    }

    @Override
    public void initialize() {
        timer.reset();
        follower.hold(target);
    }

    @Override
    public boolean isFinished() {
        Pose pose = follower.pose();
        double dist = Math.hypot(target.x() - pose.x(), target.y() - pose.y());
        double headingErr = Math.toDegrees(Math.abs(Angle.normalizeSigned(target.heading() - pose.heading())));
        double speed = follower.velocity().linSpeed();
        double turn = Math.abs(Math.toDegrees(follower.twist().omega));
        boolean settled = speed < AUTO_SETTLE_SPEED_IPS && turn < AUTO_SETTLE_TURN_DPS
                && dist < AUTO_SETTLE_POS_IN && headingErr < AUTO_SETTLE_HEADING_DEG;
        return settled || timer.seconds() >= AUTO_SETTLE_MAX_S;
    }

    @Override
    public void end(boolean interrupted) {
        follower.hold(target);   // keep holding
    }

    /** True when it ended on the time limit, not because the robot settled (for logs). */
    public boolean timedOut() {
        return timer.seconds() >= AUTO_SETTLE_MAX_S;
    }
}
