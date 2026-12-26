package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED UP V4 = V3 (preload shot, garden + nudge, MID turn, shot 2 at SHOOT) + FLOWER pickup, shot 3 FROM THE FLOWER,
 * park from the flower. Copy of sankalp_red_up_2_tip_park_v3 (2026-12-26) - change V4 here, V3 there.
 *
 * Order: preloadToGarden -> gardenToShoot -> (turn at MID) -> gardenHeadingChange -> shootToFlower -> (shot 3 here)
 *        -> flowerToPark.  If the auto has no time for the flower: shootToPark instead.  Start the follower at START.
 *
 * FLOWER: V4 LOGs 2026-12-26 (4 runs): the robot is STOPPED BY THE FLOWER at y 125.4-126.0, so a FLOWER y of 127.75
 * could never be reached - the path pushed (forward power ~0.8, heading twisted to 86-87) until its 4 s timeout.
 * Now y 125.75 = where the robot touches the flower (still a light push). x 46.25 = your "updated floser poses".
 * FLOWER_CONTROL straight below the flower (same x) = the last part drives straight UP, intake first into the flower.
 * flowerToPark first backs straight DOWN off the flower (control point below), then goes left to PARK, holding 90.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive.
 */
public class sankalp_red_up_2_tip_flower_park_v4 {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses (V3 values)
    public static final Pose START          = DEG.of(40.75,   8.75, 270);   // = shoot pose 1 (preloads -> red UP hive)
    public static final Pose GARDEN         = DEG.of( 5.75,   8.75, 270);
    public static final Pose MID            = DEG.of(23.00,  63.57, 270);   // end of gardenToShoot, the robot stops here
    public static final Pose SHOOT          = DEG.of(28.00, 127.00,  90);   // shoot pose 2 (garden pollen)
    public static final Pose FLOWER         = DEG.of(46.25, 125.75,  90);   // flower pickup + SHOT 3 (front against the flower)
    public static final Pose PARK           = DEG.of( 8.00, 120.00,  90);

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(24.81,  40.51, 0);   // start  -> garden
    public static final Pose MID_CONTROL    = DEG.of(23.72,  40.48, 0);   // garden -> mid
    public static final Pose FLOWER_CONTROL = DEG.of(46.25, 110.75, 0);   // shoot -> flower (same x as FLOWER: last part straight up)
    public static final Pose FLOWER_PARK_CONTROL = DEG.of(46.25, 116.00, 0); // flower -> park (backs straight down off the flower first)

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

    //    (at FLOWER: intake, then SHOT 3 from here - no driving back to SHOOT)

    // 5. flower -> park, holding 90: straight down off the flower, then left        (NEW in V4)
    public static Path flowerToPark() {
        return Paths.curve(FLOWER, FLOWER_PARK_CONTROL, PARK).linear(FLOWER, PARK);
    }

    // 5b. shoot -> park, holding 90 (strafes left) - only when the flower is SKIPPED (no time left)
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}
