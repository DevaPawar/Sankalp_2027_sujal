package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED DOWN (sujal) - preload at shoot, then park.
 * From sankalp_red_down_half_tip_park_sujal.pp.json (Pedro visualizer v2.0.0, key values kept below).
 *
 * Order: shootToPark
 * Start the follower at START (= the shoot pose). Heading 180 (front to the RED wall) the whole auto.
 * Robot side flush against the top wall: y 135.75 + 11.5 / 2 = 141.5.
 */
public class sankalp_red_down_half_tip_park_sujal {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START = DEG.of(31.75, 135.75, 180);   // also the shoot pose
    public static final Pose SHOOT = START;
    public static final Pose PARK  = DEG.of(10.41, 122.14, 180);

    // 1. start/shoot -> park, holding 180
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}

/* ===== Visualizer file (sankalp_red_down_half_tip_park_sujal.pp.json), key values =====

startPoint : x 31.75, y 135.75, headingDeg 90   <- NOT used: the line holds 180, and at 90 the robot
                                                   (17.75 long) would reach y 144.6, through the top wall
line "preload_and_park" (atomic, no control points, no waits):
    endPoint : x 10.406277843067128, y 122.13874618417661   (rounded to 10.41, 122.14)
    heading  : linear, startDeg 180, endDeg 180
sequence   : preload_and_park
*/
