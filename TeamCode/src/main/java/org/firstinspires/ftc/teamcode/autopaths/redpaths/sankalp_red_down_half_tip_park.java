package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED DOWN - preload at shoot, then park.
 * From sankalp_red_down_half_tip_park.pp.json (Pedro v3 visualizer export, original kept below).
 *
 * Order: shootToPark
 * Start the follower at START (= the shoot pose). Heading 90 the whole auto.
 */
public class sankalp_red_down_half_tip_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START = DEG.of(28.75, 132.75, 90);   // also the shoot pose
    public static final Pose SHOOT = START;
    public static final Pose PARK  = DEG.of(10.75, 122.75, 90);

    // 1. start/shoot -> park, holding 90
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
    private final Pose preloadandpark = poseFactory.of(10.75, 122.75, 90);

    public Path preloadandpark() {
        return Paths.line(start, preloadandpark).linear(start, preloadandpark);
    }
}
*/
