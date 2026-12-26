package org.firstinspires.ftc.teamcode.sujal;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.Subsystem;

import java.util.function.Consumer;

/*
 * Runs a command EXACTLY as it is (same initialize / execute / isFinished / end, same loops) and calls
 * onStart just before it starts and onEnd just after it ends - for run log lines at the exact moment a path
 * or a turn starts / ends. No extra command in the list, so no extra loop between the steps.
 */
public class LoggedCommand extends CommandBase {

    private final Command inner;
    private final Runnable onStart;
    private final Consumer<Boolean> onEnd;   // argument: interrupted

    public LoggedCommand(Command inner, Runnable onStart, Consumer<Boolean> onEnd) {
        this.inner = inner;
        this.onStart = onStart;
        this.onEnd = onEnd;
        addRequirements(inner.getRequirements().toArray(new Subsystem[0]));
    }

    @Override
    public void initialize() {
        onStart.run();
        inner.initialize();
    }

    @Override
    public void execute() {
        inner.execute();
    }

    @Override
    public boolean isFinished() {
        return inner.isFinished();
    }

    @Override
    public void end(boolean interrupted) {
        inner.end(interrupted);
        onEnd.accept(interrupted);
    }
}
