package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED DOWN - preload at shoot, flower intake, back to shoot, then park.
 * From sankalp_red_down_full_tip_flowerintake_and_park.pp.json (Pedro v3 visualizer export, original kept below).
 *
 * Order: shootToFlower -> flowerToShoot -> shootToPark
 * Start the follower at START (= the shoot pose). Heading 90 the whole auto.
 */
public class sankalp_red_down_full_tip_flowerintake_and_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START          = DEG.of(28.75, 132.75, 90);   // also the shoot pose
    public static final Pose SHOOT          = START;
    public static final Pose FLOWER         = DEG.of(46.75, 127.75, 90);
    public static final Pose PARK           = DEG.of(10.75, 122.75, 90);

    // Bezier control point (heading not used)
    public static final Pose FLOWER_CONTROL = DEG.of(46.75, 110.75, 0);   // shoot <-> flower

    // 1. start/shoot -> flower, holding 90
    public static Path shootToFlower() {
        return Paths.curve(SHOOT, FLOWER_CONTROL, FLOWER).linear(SHOOT, FLOWER);
    }

    // 2. flower -> shoot, holding 90
    public static Path flowerToShoot() {
        return Paths.curve(FLOWER, FLOWER_CONTROL, SHOOT).linear(FLOWER, SHOOT);
    }

    // 3. shoot -> park, holding 90
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}

/* ===== Original visualizer export, kept for reference =====

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Paths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(28.75, 132.75, 90);
    private final Pose preloadtoflower = poseFactory.of(46.75, 127.75, 90);
    private final Pose preloadtoflowerControl1 = poseFactory.of(46.75, 110.75, 0);
    private final Pose flowertoshootStart = poseFactory.of(46.75, 127.75, 90);
    private final Pose flowertoshoot = poseFactory.of(28.75, 132.75, 90);
    private final Pose flowertoshootControl1 = poseFactory.of(46.75, 110.75, 0);
    private final Pose flowertoParkStart = poseFactory.of(28.75, 132.75, 90);
    private final Pose flowertoPark = poseFactory.of(10.75, 122.75, 90);

    public Path preloadtoflower() {
        return Paths.curve(start, preloadtoflowerControl1, preloadtoflower).linear(start, preloadtoflower);
    }

    public Path flowertoshoot() {
        return Paths.curve(flowertoshootStart, flowertoshootControl1, flowertoshoot).linear(flowertoshootStart, flowertoshoot);
    }

    public Path flowertoPark() {
        return Paths.line(flowertoParkStart, flowertoPark).linear(flowertoParkStart, flowertoPark);
    }
}
*/
