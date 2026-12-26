package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;

/*
 * NUDGE (2026-12-26): after a path into pollen, back out a little the way the robot came in and drive in again,
 * so pollen stuck at the intake mouth gets pulled in. The intake keeps running (IntakeUntilFullCommand next to it).
 *
 *   new NudgeCommand(follower, path, intake::wasFull)    run right after the PathCommand of that path
 *
 *   1. wait AUTO_NUDGE_WAIT_S holding the path end (pollen often goes in by itself; robot settles)
 *   2. OUT: hold the end pose moved AUTO_NUDGE_BACK_IN back along the direction the path ARRIVED from
 *      (same heading - no turning). Backing out the way it came in = space the robot just drove through.
 *   3. IN : hold the path end again
 *      2 + 3 are done AUTO_NUDGE_TIMES times; each move ends when the robot is within 0.5 in or after
 *      AUTO_NUDGE_STEP_MAX_S (going IN it may stop on the wall / pollen before reaching the point: fine).
 *   Skipped / stopped as soon as `full` is true (all 4 beams), or at once when AUTO_NUDGE_TIMES = 0.
 * Ends holding the path end pose. follower.update() must be called every loop by the OpMode.
 */
public class NudgeCommand extends CommandBase {

    private static final double REACHED_IN = 0.5;

    private enum Phase { WAIT, OUT, IN, DONE }

    private final Follower follower;
    private final Pose base;          // path end
    private final double backX, backY; // unit vector: back along the arrival direction
    private final BooleanSupplier full;
    private final ElapsedTime timer = new ElapsedTime();

    private Phase phase;
    private int done;                 // completed OUT+IN moves
    private Pose out;

    public NudgeCommand(Follower follower, Path path, BooleanSupplier full) {
        this.follower = follower;
        this.base = path.endPose();
        this.full = full;
        Pose before = path.get(0.97);                       // a bit before the end -> arrival direction
        double dx = before.x() - base.x(), dy = before.y() - base.y();
        double len = Math.hypot(dx, dy);
        if (len < 1e-6) {                                   // degenerate: straight back from the heading
            dx = -Math.cos(base.heading());
            dy = -Math.sin(base.heading());
            len = 1.0;
        }
        backX = dx / len;
        backY = dy / len;
    }

    @Override
    public void initialize() {
        out = new Pose(base.x() + backX * AUTO_NUDGE_BACK_IN, base.y() + backY * AUTO_NUDGE_BACK_IN, base.heading());
        done = 0;
        phase = AUTO_NUDGE_TIMES <= 0 ? Phase.DONE : Phase.WAIT;
        follower.hold(base);
        timer.reset();
    }

    @Override
    public void execute() {
        if (phase == Phase.DONE) return;
        if (full.getAsBoolean()) {                          // got everything: stop nudging
            go(Phase.DONE, base);
            return;
        }
        switch (phase) {
            case WAIT:
                if (timer.seconds() >= AUTO_NUDGE_WAIT_S) go(Phase.OUT, out);
                break;
            case OUT:
                if (reached(out)) go(Phase.IN, base);
                break;
            case IN:
                if (reached(base)) {
                    done++;
                    if (done >= AUTO_NUDGE_TIMES) go(Phase.DONE, base);
                    else go(Phase.OUT, out);
                }
                break;
            default:
                break;
        }
    }

    @Override
    public boolean isFinished() {
        return phase == Phase.DONE;
    }

    @Override
    public void end(boolean interrupted) {
        follower.hold(base);
    }

    /** WAIT / OUT / IN / DONE + move count (telemetry, logs). */
    public String status() {
        return phase + " " + done + "/" + AUTO_NUDGE_TIMES;
    }

    /** Where OUT goes (logs / drawing). */
    public Pose outPose() {
        return new Pose(base.x() + backX * AUTO_NUDGE_BACK_IN, base.y() + backY * AUTO_NUDGE_BACK_IN, base.heading());
    }

    private boolean reached(Pose p) {
        Pose r = follower.pose();
        return Math.hypot(p.x() - r.x(), p.y() - r.y()) < REACHED_IN || timer.seconds() >= AUTO_NUDGE_STEP_MAX_S;
    }

    private void go(Phase next, Pose hold) {
        phase = next;
        follower.hold(hold);
        timer.reset();
    }
}
