package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

/*
 * Carries the robot pose from an auto to the next TeleOp (static = survives between OpModes
 * until the Robot Controller app restarts). The autos save it when they stop; TeleOp 1 / 3 / 4 read it
 * (GlobalsTeleOp.USE_AUTO_END_POSE) and clear it so a later TeleOp doesn't reuse an old pose.
 *
 * STOP GLITCH (found in the V3 LOG runs, 2026-12-26): in the loop where STOP is pressed the hubs already return
 * junk (encoders ~0, all beams "broken"), so that one follower.update() moves the pose ~18 in (500+ in/s).
 * Saving follower.pose() at STOP saved THAT pose and TeleOp started 18 in off. So the autos call
 *   track(follower, isStopRequested())   every RUN loop right after follower.update()
 *   saveAutoEnd(follower)                 at STOP (instead of autoEndPose = follower.pose())
 * and the pose from the last loop BEFORE STOP is saved.
 */
public class PoseStore {

    public static Pose autoEndPose = null;

    private static Pose lastGood = null;

    /** Every RUN loop, right after follower.update(): remembers the pose, except in the loop STOP was pressed in. */
    public static void track(Follower follower, boolean stopRequested) {
        if (!stopRequested) lastGood = follower.pose();
    }

    /** The last pose track() kept (null if none yet). */
    public static Pose lastGood() {
        return lastGood;
    }

    /** At STOP: saves the last good pose for TeleOp (follower.pose() if track() was never called). */
    public static void saveAutoEnd(Follower follower) {
        autoEndPose = lastGood != null ? lastGood : follower.pose();
        lastGood = null;
    }

    /** The saved auto end pose, then forgets it. null if no auto ran since the last TeleOp. */
    public static Pose take() {
        Pose p = autoEndPose;
        autoEndPose = null;
        return p;
    }
}
