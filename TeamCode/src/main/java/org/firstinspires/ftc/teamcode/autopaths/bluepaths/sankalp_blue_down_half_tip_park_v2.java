package org.firstinspires.ftc.teamcode.autopaths.bluepaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * BLUE DOWN HALF TIP PARK V2 (2026-12-30) = redpaths/sankalp_red_down_half_tip_park_v2 turned 180 deg around the field
 * centre (x -> 141.5 - x, y -> 141.5 - y, heading + 180). Red comments below, for blue: heading 270, "up" = down.
 * RED DOWN HALF TIP PARK V2 (2026-12-29) = Red Down Half Tip Park (preload shot at START, park)
 * + the FLOWER of Red Up V4: after the preload shot, START -> FLOWER (intake + nudge), SHOT 2 FROM THE FLOWER,
 * then FLOWER -> PARK.  If there is no time for the flower: startToPark (= the old half tip park path).
 *
 * START / PARK = sankalp_red_down_half_tip_park.  FLOWER / FLOWER_CONTROL / FLOWER_PARK_CONTROL = the red up V4
 * flower (same spot -> the same turret / shooter / hood numbers work for the flower shot).
 * Heading 90 the whole auto (front = intake up into the flower). Heading in degrees, 0 = +x, CCW positive.
 */
public class sankalp_blue_down_half_tip_park_v2 {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START          = DEG.of(112.75,   8.75, 270);   // = shoot pose 1 (front against the top wall)
    public static final Pose FLOWER         = DEG.of( 95.50,  14.50, 270);   // = red up V4 FLOWER: pickup + flower shot
    public static final Pose PARK           = DEG.of(133.50,  16.50, 270);   // = half tip park

    // Bezier control points (heading not used)
    public static final Pose FLOWER_CONTROL      = DEG.of( 95.75,  30.75, 0);   // start -> flower: down + right, last part straight UP
    public static final Pose FLOWER_PARK_CONTROL = DEG.of( 95.50,  25.50, 0);   // flower -> park: straight DOWN off the flower first

    // 1. start -> flower, holding 90 (lowest point y ~119.7, then straight up into the flower)
    public static Path startToFlower() {
        return Paths.curve(START, FLOWER_CONTROL, FLOWER).linear(START, FLOWER);
    }

    //    (at FLOWER: intake + nudge, then the FLOWER SHOT from here)

    // 2. flower -> park, holding 90: straight down off the flower, then left
    public static Path flowerToPark() {
        return Paths.curve(FLOWER, FLOWER_PARK_CONTROL, PARK).linear(FLOWER, PARK);
    }

    // 2b. start -> park, holding 90 - only when the flower is SKIPPED (= the old half tip park path)
    public static Path startToPark() {
        return Paths.line(START, PARK).linear(START, PARK);
    }
}
