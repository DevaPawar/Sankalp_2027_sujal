package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED UP V4 = V3 (preload shot, garden + nudge, MID turn, shot) + FLOWER pickup and a 3rd shot, then park.
 * Copy of sankalp_red_up_2_tip_park_v3 (2026-12-26, SHOOT 28, 127 / PARK 8, 120) - change V4 here, V3 there.
 *
 * Order: preloadToGarden -> gardenToShoot -> (turn at MID) -> gardenHeadingChange -> shootToFlower -> flowerToShoot
 *        -> shootToPark.  Start the follower at START.
 *
 * FLOWER (45.75, 127.75, 90) + FLOWER_CONTROL (45.75, 110.75): every other flower auto here uses x 46.75
 * (red down full tip, blue down full tip, red/blue up 2 tip V2); V4 is 1 in further LEFT so the robot is centred. The control point straight BELOW the flower
 * makes the robot drive the last part straight UP, front (intake) first into the flower, holding 90.
 * shootToFlower dips to y ~119 between SHOOT and FLOWER (nothing there: hive top is y 91.4). Robot top edge at
 * FLOWER = 136.6 (top wall 141.5). flowerToShoot uses the same control point back, so it arrives at SHOOT
 * moving up-left, holding 90.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive.
 */
public class sankalp_red_up_2_tip_flower_park_v4 {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses (V3 values)
    public static final Pose START          = DEG.of(40.75,   8.75, 270);   // = shoot pose 1 (preloads -> red UP hive)
    public static final Pose GARDEN         = DEG.of( 5.75,   8.75, 270);
    public static final Pose MID            = DEG.of(23.00,  63.57, 270);   // end of gardenToShoot, the robot stops here
    public static final Pose SHOOT          = DEG.of(28.00, 127.00,  90);   // shoot pose 2 = also shoot pose 3 (after the flower)
    public static final Pose FLOWER         = DEG.of(45.75, 127.75,  90);   // flower pickup (front into the flower)
                                                                      // 1 in LEFT of the other autos' 46.75 (centred, 2026-12-26)
    public static final Pose PARK           = DEG.of( 8.00, 120.00,  90);

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(24.81,  40.51, 0);   // start  -> garden
    public static final Pose MID_CONTROL    = DEG.of(23.72,  40.48, 0);   // garden -> mid
    public static final Pose FLOWER_CONTROL = DEG.of(45.75, 110.75, 0);   // shoot <-> flower (same x as FLOWER: last part straight up)

    // Turn on the spot at MID: 270 -> 89.9 (the auto forces CLOCKWISE, TurnCommand.Direction.CW)
    public static final double MID_TURN_HEADING_DEG = 89.9;
    public static final Pose MID_TURNED     = DEG.of(23.00,  63.57, MID_TURN_HEADING_DEG);
    private static final Pose MID_90        = DEG.of(23.00,  63.57,  90);

    // 1. start -> garden, holding 270 (then the NUDGE in the auto)
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> mid, holding 270 (back leading)
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, MID_CONTROL, MID).linear(GARDEN, MID);
    }

    //    (at MID: turn on the spot to MID_TURNED - TurnCommand in the auto, not a path)

    // 3. mid -> shoot, straight line, holding 90
    public static Path gardenHeadingChange() {
        return Paths.line(MID_90, SHOOT).linear(MID_90, SHOOT);
    }

    // 4. shoot -> flower, holding 90, last part straight up into the flower       (NEW in V4)
    public static Path shootToFlower() {
        return Paths.curve(SHOOT, FLOWER_CONTROL, FLOWER).linear(SHOOT, FLOWER);
    }

    // 5. flower -> shoot, holding 90                                               (NEW in V4)
    public static Path flowerToShoot() {
        return Paths.curve(FLOWER, FLOWER_CONTROL, SHOOT).linear(FLOWER, SHOOT);
    }

    // 6. shoot -> park, holding 90 (strafes left)
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}
