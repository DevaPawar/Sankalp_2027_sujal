package org.firstinspires.ftc.teamcode.autopaths.bluepaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * BLUE DOWN - preload at shoot, then park.
 * = redpaths/sankalp_red_down_half_tip_park turned 180 deg around the field centre (70.75, 70.75):
 *     x -> 141.5 - x,  y -> 141.5 - y,  heading -> heading + 180
 *
 * Order: shootToPark
 * Start the follower at START (= the shoot pose). Heading 270 the whole auto.
 */
public class sankalp_blue_down_half_tip_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses                                              red pose (before the 180 deg turn)
    public static final Pose START = DEG.of(112.75,  8.75, 270);   // (28.75, 132.75, 90)  also the shoot pose
    public static final Pose SHOOT = START;
    public static final Pose PARK  = DEG.of(130.75, 18.75, 270);   // (10.75, 122.75, 90)

    // 1. start/shoot -> park, holding 270
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}
