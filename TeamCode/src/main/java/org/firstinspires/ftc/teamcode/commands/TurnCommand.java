package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.AUTO_TURN_ACCEL_DPS2;
import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.AUTO_TURN_MAX_DPS;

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
 * The follower holds the target pose's x, y the whole time, so the robot stays on that point.
 * Direction: pass Direction.CW / CCW to force it (2026-12-26: needed for a 180 deg turn - after the settle the
 * robot faces EXACTLY 270, so "the shorter way" to 89.9 flipped between CW and CCW from run to run, the logs
 * show both). A forced direction is only used when the turn is bigger than 90 deg; a small one always goes the
 * short way (so a robot that is already 1 deg past the target does not spin all the way round).
 * Without a direction (4 arguments) = the shorter way.
 *
 * SPEED-LIMITED (2026-12-26): the heading it holds does NOT jump to the target. It moves there at most
 * AUTO_TURN_MAX_DPS, speeding up / slowing down at AUTO_TURN_ACCEL_DPS2 (GlobalsAuto, Dashboard).
 * Why: the V3 LOGs showed the old jump asking for 6x full turn power for a 176 deg error. The wheels maxed out,
 * Pedro scaled the position hold down to ~15 %, the robot slid ~10 in, spun at 550 deg/s and overshot 90 by
 * 11-17 deg, then turned back. With a moving target the error stays small, nothing maxes out, the position hold
 * keeps working and the turn stops where it should.
 * Ends still holding the target pose. follower.update() must be called every loop by the OpMode.
 */
public class TurnCommand extends CommandBase {

    public enum Direction { SHORTEST, CW, CCW }

    private static final double STOPPED_TURN_DEG_S = 10.0;   // "nearly stopped turning"

    private final Follower follower;
    private final Pose target;
    private final double toleranceRad;
    private final double timeoutSeconds;
    private final Direction forced;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private double setpoint;    // heading held right now (rad, unwrapped)
    private double goal;        // final heading (rad, unwrapped, same turn as setpoint)
    private double rate;        // how fast the setpoint moves now (rad/s, >= 0)
    private double direction;   // +1 CCW, -1 CW

    public TurnCommand(Follower follower, Pose target, double toleranceDeg, double timeoutSeconds) {
        this(follower, target, toleranceDeg, timeoutSeconds, Direction.SHORTEST);
    }

    public TurnCommand(Follower follower, Pose target, double toleranceDeg, double timeoutSeconds, Direction direction) {
        this.forced = direction;
        this.follower = follower;
        this.target = target;
        this.toleranceRad = Math.toRadians(toleranceDeg);
        this.timeoutSeconds = timeoutSeconds;
    }

    @Override
    public void initialize() {
        timer.reset();
        loopTimer.reset();
        setpoint = follower.pose().heading();
        double turn = Angle.normalizeSigned(target.heading() - setpoint);   // the shorter way, -180..180
        if (Math.abs(turn) > Math.PI / 2) {                                  // big turn: forced direction
            if (forced == Direction.CW && turn > 0) turn -= 2 * Math.PI;
            if (forced == Direction.CCW && turn < 0) turn += 2 * Math.PI;
        }
        goal = setpoint + turn;
        direction = Math.signum(turn);
        rate = 0.0;
        holdSetpoint();
    }

    @Override
    public void execute() {
        double dt = Math.min(loopTimer.seconds(), 0.1);   // a slow loop must not make the target jump
        loopTimer.reset();

        double maxRate = Math.toRadians(Math.max(AUTO_TURN_MAX_DPS, 1.0));
        double accel = Math.toRadians(Math.max(AUTO_TURN_ACCEL_DPS2, 1.0));
        double left = Math.abs(goal - setpoint);

        // trapezoid: speed up at accel, cruise at maxRate, slow down so the rate reaches 0 at the goal
        double stopRate = Math.sqrt(2.0 * accel * left);
        rate = Math.min(Math.min(rate + accel * dt, maxRate), stopRate);

        double step = rate * dt;
        setpoint = step >= left ? goal : setpoint + direction * step;
        holdSetpoint();
    }

    @Override
    public boolean isFinished() {
        boolean setpointThere = setpoint == goal;
        double error = Math.abs(Angle.normalizeSigned(target.heading() - follower.pose().heading()));
        double turnRate = Math.abs(Math.toDegrees(follower.twist().omega));
        return (setpointThere && error < toleranceRad && turnRate < STOPPED_TURN_DEG_S)
                || timer.seconds() >= timeoutSeconds;
    }

    @Override
    public void end(boolean interrupted) {
        follower.hold(target);   // keep holding the turned pose
    }

    private void holdSetpoint() {
        follower.hold(new Pose(target.x(), target.y(), Angle.normalize(setpoint)));
    }
}
