package org.firstinspires.ftc.teamcode.autopaths.bluepaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * BLUE UP V4 = redpaths/sankalp_red_up_2_tip_flower_park_v4 turned 180 deg around the field centre (70.75, 70.75),
 * 2026-12-29 (same as the other blue paths):   x -> 141.5 - x,  y -> 141.5 - y,  heading -> heading + 180.
 * The field is the same after a 180 deg turn, so the robot does exactly what the red V4 does, on the blue side.
 * Fine-tune the blue poses HERE (the red file is not used by the blue auto).
 *
 * Order: preloadToGarden -> gardenToShoot -> (turn at MID) -> gardenHeadingChange -> shootToFlower -> (shot 3 here)
 *        -> flowerToPark.  If the auto has no time for the flower: shootToPark instead.  Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive.
 */
public class sankalp_blue_up_2_tip_flower_park_v4 {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses                                                                    red V4 pose (before the 180 deg turn)
    public static final Pose START          = DEG.of(100.75, 132.75,  90);   // (40.75,   8.75, 270) shoot pose 1 -> blue UP hive
    public static final Pose GARDEN         = DEG.of(135.75, 132.75,  90);   // ( 5.75,   8.75, 270)
    public static final Pose MID            = DEG.of(118.50,  77.93,  90);   // (23.00,  63.57, 270) the robot stops here
    public static final Pose SHOOT          = DEG.of(113.50,  14.50, 270);   // (28.00, 127.00,  90) shoot pose 2
    public static final Pose FLOWER         = DEG.of( 95.25,  15.50, 270);   // (46.25, 126.00,  90) flower + SHOT 3
    public static final Pose PARK           = DEG.of(133.50,  21.50, 270);   // ( 8.00, 120.00,  90)

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(116.69, 100.99, 0);     // start  -> garden   (24.81,  40.51)
    public static final Pose MID_CONTROL    = DEG.of(117.78, 101.02, 0);     // garden -> mid      (23.72,  40.48)
    public static final Pose FLOWER_CONTROL = DEG.of( 95.75,  30.75, 0);     // shoot  -> flower   (45.75, 110.75)
    public static final Pose FLOWER_PARK_CONTROL = DEG.of(95.25, 25.50, 0);  // flower -> park     (46.25, 116.00)

    // Turn on the spot at MID: 90 -> 269.9 (the auto forces CLOCKWISE, TurnCommand.Direction.CW - same as red)
    public static final double MID_TURN_HEADING_DEG = 269.9;
    public static final Pose MID_TURNED     = DEG.of(118.50,  77.93, MID_TURN_HEADING_DEG);
    private static final Pose MID_270       = DEG.of(118.50,  77.93, 270);

    // 1. start -> garden, holding 90 (then the NUDGE in the auto)
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> mid, holding 90 (back leading)
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, MID_CONTROL, MID).linear(GARDEN, MID);
    }

    //    (at MID: turn on the spot to MID_TURNED - TurnCommand in the auto, not a path)

    // 3. mid -> shoot, straight line, holding 270
    public static Path gardenHeadingChange() {
        return Paths.line(MID_270, SHOOT).linear(MID_270, SHOOT);
    }

    // 4. shoot -> flower, holding 270, last part straight into the flower
    public static Path shootToFlower() {
        return Paths.curve(SHOOT, FLOWER_CONTROL, FLOWER).linear(SHOOT, FLOWER);
    }

    //    (at FLOWER: intake, then SHOT 3 from here - no driving back to SHOOT)

    // 5. flower -> park, holding 270: straight back off the flower first, then across
    public static Path flowerToPark() {
        return Paths.curve(FLOWER, FLOWER_PARK_CONTROL, PARK).linear(FLOWER, PARK);
    }

    // 5b. shoot -> park, holding 270 - only when the flower is SKIPPED (no time left)
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}
