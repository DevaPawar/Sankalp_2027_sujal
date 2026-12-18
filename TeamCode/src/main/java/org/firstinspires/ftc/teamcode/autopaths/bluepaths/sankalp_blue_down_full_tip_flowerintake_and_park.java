package org.firstinspires.ftc.teamcode.autopaths.bluepaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * BLUE DOWN - preload at shoot, flower intake, back to shoot, then park.
 * = redpaths/sankalp_red_down_full_tip_flowerintake_and_park turned 180 deg around the field centre (70.75, 70.75):
 *     x -> 141.5 - x,  y -> 141.5 - y,  heading -> heading + 180
 *
 * Order: shootToFlower -> flowerToShoot -> shootToPark
 * Start the follower at START (= the shoot pose). Heading 270 the whole auto.
 */
public class sankalp_blue_down_full_tip_flowerintake_and_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses                                                       red pose (before the 180 deg turn)
    public static final Pose START          = DEG.of(112.75,  8.75, 270);   // (28.75, 132.75, 90)  also the shoot pose
    public static final Pose SHOOT          = START;
    public static final Pose FLOWER         = DEG.of( 94.75, 13.75, 270);   // (46.75, 127.75, 90)
    public static final Pose PARK           = DEG.of(130.75, 18.75, 270);   // (10.75, 122.75, 90)

    // Bezier control point (heading not used)
    public static final Pose FLOWER_CONTROL = DEG.of( 94.75, 30.75, 0);     // shoot <-> flower  (46.75, 110.75)

    // 1. start/shoot -> flower, holding 270
    public static Path shootToFlower() {
        return Paths.curve(SHOOT, FLOWER_CONTROL, FLOWER).linear(SHOOT, FLOWER);
    }

    // 2. flower -> shoot, holding 270
    public static Path flowerToShoot() {
        return Paths.curve(FLOWER, FLOWER_CONTROL, SHOOT).linear(FLOWER, SHOOT);
    }

    // 3. shoot -> park, holding 270
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}
