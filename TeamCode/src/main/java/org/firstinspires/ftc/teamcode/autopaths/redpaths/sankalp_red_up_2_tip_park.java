package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * RED UP - preload to garden, 2 tips at shoot (garden pickup + flower pickup), then park.
 * From sankalp_red_up_2_tip_park.pp.json (Pedro v3 visualizer export, original kept below).
 *
 * Order: preloadToGarden -> gardenToShoot -> shootToFlower -> flowerToShoot -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. Linear heading always takes the
 * shortest turn, which is why gardenToShoot ends at 89.9 (not 90): 270 -> 89.9 is a
 * 179.9 deg counter-clockwise turn, while 270 -> 90 would be exactly 180 and could go either way.
 */
public class sankalp_red_up_2_tip_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
//    public static final Pose START          = DEG.of(28.75,   8.75, 270);
    public static final Pose START          = PoseFactory.degrees().of(28.75,   8.75, 270);
    public static final Pose GARDEN         = DEG.of( 5.75,   8.75, 270);
    public static final Pose SHOOT          = DEG.of(28.75, 132.75,  90);
    public static final Pose FLOWER         = DEG.of(46.75, 127.75,  90);
    public static final Pose PARK           = DEG.of(10.75, 122.75,  90);

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(19.75,  41.75, 0);   // start  -> garden
    public static final Pose SHOOT_CONTROL  = DEG.of(28.75,  32.75, 0);   // garden -> shoot
    public static final Pose FLOWER_CONTROL = DEG.of(46.75, 110.75, 0);   // shoot <-> flower

    // Turn at shoot during gardenToShoot
    public static final double SHOOT_TURN_START_T = 0.7;
    public static final double SHOOT_ARRIVE_HEADING_DEG = 89.9;

    // 1. start -> garden, holding 270
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> shoot, hold 270 for the first 70 %, then turn counter-clockwise to 89.9
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, SHOOT_CONTROL, SHOOT).heading(Interpolator.piecewise()
                .until(SHOOT_TURN_START_T, Interpolator.constant(Math.toRadians(270)))
                .until(1, Interpolator.linear(Math.toRadians(270), Math.toRadians(SHOOT_ARRIVE_HEADING_DEG))));
    }

    // 3. shoot -> flower, holding 90
    public static Path shootToFlower() {
        return Paths.curve(SHOOT, FLOWER_CONTROL, FLOWER).linear(SHOOT, FLOWER);
    }

    // 4. flower -> shoot, holding 90
    public static Path flowerToShoot() {
        return Paths.curve(FLOWER, FLOWER_CONTROL, SHOOT).linear(FLOWER, SHOOT);
    }

    // 5. shoot -> park, holding 90
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}

/* ===== Original visualizer export (2026-12-04), kept for reference =====

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class Paths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(28.75, 8.75, 270);
    private final Pose preloadtoGarden = poseFactory.of(5.75, 8.75, 270);
    private final Pose preloadtoGardenControl1 = poseFactory.of(19.75, 41.75, 0);
    private final Pose gardentoshoot = poseFactory.of(28.75, 132.75, 449.9);
    private final Pose gardentoshootControl1 = poseFactory.of(28.75, 32.75, 0);
    private final Pose gardentoshootSegment1Start = poseFactory.of(28.75, 132.75, 270);
    private final Pose gardentoshootSegment1End = poseFactory.of(28.75, 132.75, 270);
    private final Pose gardentoshootSegment2Start = poseFactory.of(28.75, 132.75, 270);
    private final Pose gardentoshootSegment2End = poseFactory.of(28.75, 132.75, 89.9);
    private final Pose shoottoflowerStart = poseFactory.of(28.75, 132.75, 90);
    private final Pose shoottoflower = poseFactory.of(46.75, 127.75, 90);
    private final Pose shoottoflowerControl1 = poseFactory.of(46.75, 110.75, 0);
    private final Pose flowertoshootStart = poseFactory.of(46.75, 127.75, 90);
    private final Pose flowertoshoot = poseFactory.of(28.75, 132.75, 90);
    private final Pose flowertoshootControl1 = poseFactory.of(46.75, 110.75, 0);
    private final Pose shoottoparkStart = poseFactory.of(28.75, 132.75, 90);
    private final Pose shoottopark = poseFactory.of(10.75, 122.75, 90);

    public Path preloadtoGarden() {
        return Paths.curve(start, preloadtoGardenControl1, preloadtoGarden).linear(start, preloadtoGarden);
    }

    public Path gardentoshoot() {
        return Paths.curve(preloadtoGarden, gardentoshootControl1, gardentoshoot).heading(Interpolator.piecewise().until(0.7, Interpolator.linear(gardentoshootSegment1Start, gardentoshootSegment1End)).until(1, Interpolator.linear(gardentoshootSegment2Start, gardentoshootSegment2End)));
    }

    public Path shoottoflower() {
        return Paths.curve(shoottoflowerStart, shoottoflowerControl1, shoottoflower).linear(shoottoflowerStart, shoottoflower);
    }

    public Path flowertoshoot() {
        return Paths.curve(flowertoshootStart, flowertoshootControl1, flowertoshoot).linear(flowertoshootStart, flowertoshoot);
    }

    public Path shoottopark() {
        return Paths.line(shoottoparkStart, shoottopark).linear(shoottoparkStart, shoottopark);
    }
}
*/
