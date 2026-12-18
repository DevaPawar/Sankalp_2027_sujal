package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

/*
 * Carries the robot pose from an auto to the next TeleOp (static = survives between OpModes
 * until the Robot Controller app restarts). The autos save it when they stop; TeleOp 3 reads it
 * (GlobalsTeleOp.USE_AUTO_END_POSE) and clears it so a later TeleOp doesn't reuse an old pose.
 */
public class PoseStore {

    public static Pose autoEndPose = null;

    /** The saved auto end pose, then forgets it. null if no auto ran since the last TeleOp. */
    public static Pose take() {
        Pose p = autoEndPose;
        autoEndPose = null;
        return p;
    }
}
