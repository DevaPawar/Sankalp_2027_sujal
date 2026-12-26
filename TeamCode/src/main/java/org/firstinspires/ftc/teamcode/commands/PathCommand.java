package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Follows one Pedro path (from TIS2025 Eureka2027_BioBuzz Commands/PathCommand).
 *
 *   new PathCommand(follower, path)                  no timeout, full speed
 *   new PathCommand(follower, path, 4.0)             cut off after 4 s (robot stuck)
 *   new PathCommand(follower, path, 4.0, 0.6)        ... and at most 60 % path speed
 *
 * Ends at the end of the path (atParametricEnd) or at the timeout.
 *   ARRIVED   -> holds the path's END POSE (x, y AND heading). Before 2026-12-26 it held the robot's current
 *                pose, so a few degrees of yaw while braking stayed for good (V3 LOG: shot at 82.9 deg, not 90).
 *   TIMEOUT / interrupted -> holds the current pose (robot is stuck or the plan changed: don't fight it).
 * follower.update() must be called every loop by the OpMode.
 */
public class PathCommand extends CommandBase {

    private static final double FULL_SPEED = 1.0;

    private final Follower follower;
    private final Path path;
    private final double timeoutSeconds;
    private final double power;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean started = false;
    private boolean done = false;   // set in end(): the path is over (arrived, timed out or interrupted)
    private double endedAtS = Double.NaN;   // how long the path took, fixed in end() (logs)

    public PathCommand(Follower follower, Path path) {
        this(follower, path, Double.POSITIVE_INFINITY, FULL_SPEED);
    }

    public PathCommand(Follower follower, Path path, double timeoutSeconds) {
        this(follower, path, timeoutSeconds, FULL_SPEED);
    }

    public PathCommand(Follower follower, Path path, double timeoutSeconds, double power) {
        this.follower = follower;
        this.path = path;
        this.timeoutSeconds = timeoutSeconds;
        this.power = Math.max(0.0, Math.min(1.0, power));
    }

    private Path withSpeed() {
        if (power >= FULL_SPEED) return path;
        return path.with(Constants.foresightConfig.maxPathSpeed.at(power));
    }

    @Override
    public void initialize() {
        timer.reset();
        follower.follow(withSpeed());
        started = true;
        done = false;
        endedAtS = Double.NaN;
    }

    @Override
    public boolean isFinished() {
        return started && (follower.atParametricEnd() || timer.seconds() >= timeoutSeconds);
    }

    @Override
    public void end(boolean interrupted) {
        endedAtS = timer.seconds();
        boolean arrived = !interrupted && endedAtS < timeoutSeconds;
        follower.hold(arrived ? path.endPose() : follower.pose());
        done = true;
    }

    /** True once this path has ended (for commands running next to it, e.g. "intake N s after arriving"). */
    public boolean done() {
        return done;
    }

    /** True when this path was cut off by its timeout (for telemetry / logs). Fixed once the path has ended. */
    public boolean timedOut() {
        return (done ? endedAtS : timer.seconds()) >= timeoutSeconds;
    }

    /** Seconds this path took (fixed when it ended), or so far while it runs. */
    public double seconds() {
        return done ? endedAtS : timer.seconds();
    }
}
