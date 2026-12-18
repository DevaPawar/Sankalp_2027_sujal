package org.firstinspires.ftc.teamcode.autopaths.bluepaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * BLUE UP - preload to garden, 2 tips at shoot (garden pickup + flower pickup), then park.
 * = redpaths/sankalp_red_up_2_tip_park turned 180 deg around the field centre (70.75, 70.75), 2026-12-04:
 *     x -> 141.5 - x,  y -> 141.5 - y,  heading -> heading + 180
 * (the field is the same after a 180 deg turn: red start (53.38, 9.2, 90) <-> blue start (88.12, 132.3, 270)).
 *
 * Order: preloadToGarden -> gardenToShoot -> shootToFlower -> flowerToShoot -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. gardenToShoot ends at 269.9 (not 270) so the
 * 90 -> 269.9 turn is a sure 179.9 deg counter-clockwise turn (the same direction as the red auto).
 */
public class sankalp_blue_up_2_tip_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses                                                       red pose (before the 180 deg turn)
    public static final Pose START          = DEG.of(112.75, 132.75,  90);   // (28.75,   8.75, 270)
    public static final Pose GARDEN         = DEG.of(135.75, 132.75,  90);   // ( 5.75,   8.75, 270)
    public static final Pose SHOOT          = DEG.of(112.75,   8.75, 270);   // (28.75, 132.75,  90)
    public static final Pose FLOWER         = DEG.of( 94.75,  13.75, 270);   // (46.75, 127.75,  90)
    public static final Pose PARK           = DEG.of(130.75,  18.75, 270);   // (10.75, 122.75,  90)

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(121.75,  99.75, 0);     // start  -> garden   (19.75,  41.75)
    public static final Pose SHOOT_CONTROL  = DEG.of(112.75, 108.75, 0);     // garden -> shoot    (28.75,  32.75)
    public static final Pose FLOWER_CONTROL = DEG.of( 94.75,  30.75, 0);     // shoot <-> flower   (46.75, 110.75)

    // Turn at shoot during gardenToShoot
    public static final double SHOOT_TURN_START_T = 0.7;
    public static final double SHOOT_ARRIVE_HEADING_DEG = 269.9;

    // 1. start -> garden, holding 90
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> shoot, hold 90 for the first 70 %, then turn counter-clockwise to 269.9
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, SHOOT_CONTROL, SHOOT).heading(Interpolator.piecewise()
                .until(SHOOT_TURN_START_T, Interpolator.constant(Math.toRadians(90)))
                .until(1, Interpolator.linear(Math.toRadians(90), Math.toRadians(SHOOT_ARRIVE_HEADING_DEG))));
    }

    // 3. shoot -> flower, holding 270
    public static Path shootToFlower() {
        return Paths.curve(SHOOT, FLOWER_CONTROL, FLOWER).linear(SHOOT, FLOWER);
    }

    // 4. flower -> shoot, holding 270
    public static Path flowerToShoot() {
        return Paths.curve(FLOWER, FLOWER_CONTROL, SHOOT).linear(FLOWER, SHOOT);
    }

    // 5. shoot -> park, holding 270
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}
