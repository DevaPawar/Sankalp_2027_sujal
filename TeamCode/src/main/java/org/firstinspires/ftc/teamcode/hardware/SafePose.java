package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Use SafePose.set(hardwareMap, follower, pose) INSTEAD OF follower.setPose(pose).
 *
 * THE BUG IT FIXES (found in the V3 LOG, 2026-12-26: the pose jumped 4.25 in during INIT, robot standing still):
 *   Pedro's TwoWheelLocalizer.setPose() resets the dead-wheel encoders (STOP_AND_RESET_ENCODER) and then
 *   reads them to remember "where they are now". RobotHardware puts the hubs in MANUAL bulk caching, so that
 *   read returns the OLD cached count from BEFORE the reset. On the next loop clearBulkCache() gets the real
 *   count (~0) and Pedro thinks the wheel moved (0 - old count) -> the pose jumps. The size of the jump
 *   depends on what the encoders held, so it was different every run. It also hit any setPose() in TeleOp.
 *
 * THE FIX: clear the hub cache right before setPose(), so the read inside it is a fresh one taken AFTER the
 *   reset. Done twice, so it is right even if the first fresh read came back before the hub finished the reset.
 *   Costs a few ms. Safe with any bulk caching mode (with OFF there is no cache, clearing does nothing).
 */
public final class SafePose {
    private SafePose() {}

    public static void set(HardwareMap hardwareMap, Follower follower, Pose pose) {
        for (int i = 0; i < 2; i++) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.clearBulkCache();
            follower.setPose(pose);
        }
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.clearBulkCache();
    }
}
