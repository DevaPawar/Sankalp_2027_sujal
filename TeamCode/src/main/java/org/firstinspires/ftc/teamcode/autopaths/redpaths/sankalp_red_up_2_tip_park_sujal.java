package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED UP - preload to garden, 2 tips at shoot (garden pickup + flower pickup), then park.  SUJAL version.
 * From sankalp_red_up_2_tip_park.pp_2.json (Pedro visualizer, 2026-12-25). The older path
 * (sankalp_red_up_2_tip_park) is unchanged: the other red up autos, TeleOp 4 and the M8 field tests use it.
 *
 * Differences to sankalp_red_up_2_tip_park:
 *   START  (40.75, 8.75)    was (28.75, 8.75)    -> 12 in further from the red wall
 *   start -> garden control (24.81, 40.51)       was (19.75, 41.75)
 *   garden -> shoot: turns the WHOLE path (linear 270 -> 89.9)   was: hold 270 for 70 %, then turn
 *   shoot <-> flower control (33.75, 95.75)      was (46.75, 110.75)
 *   PARK   (11.75, 120.75)  was (10.75, 122.75)
 *   GARDEN, SHOOT, FLOWER, garden -> shoot control: the same.
 *
 * Order: preloadToGarden -> gardenToShoot -> shootToFlower -> flowerToShoot -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. The JSON startPoint says 90, but its first path
 * holds 270 the whole way, so the robot starts facing DOWN (270), front on the bottom wall.
 * Linear heading always takes the shortest turn: 270 -> 89.9 is a 179.9 deg counter-clockwise turn
 * (through 0, facing the field centre halfway), the same direction as the older path.
 * For the other direction (through 180, facing the red wall halfway) use 90.1.
 * Wall check (ideal follower): turning from the very start of gardenToShoot leaves ~0.7 in between
 * a robot corner and the red wall near the garden (the older path, holding 270 first, left ~1.4 in).
 */
public class sankalp_red_up_2_tip_park_sujal {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START          = DEG.of(40.75,   8.75, 270);   // = shoot pose 1 (preloads -> red UP hive)
    public static final Pose GARDEN         = DEG.of( 5.75,   8.75, 270);
    public static final Pose SHOOT          = DEG.of(28.75, 132.75,  90);   // = shoot pose 2 (-> red DOWN hive)
    public static final Pose FLOWER         = DEG.of(46.75, 127.75,  90);
    public static final Pose PARK           = DEG.of(11.75, 120.75,  90);

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(24.81,  40.51, 0);   // start  -> garden
    public static final Pose SHOOT_CONTROL  = DEG.of(28.75,  32.75, 0);   // garden -> shoot
    public static final Pose FLOWER_CONTROL = DEG.of(33.75,  95.75, 0);   // shoot <-> flower

    // Heading at the end of gardenToShoot (see the note above: 89.9 = counter-clockwise turn)
    public static final double SHOOT_ARRIVE_HEADING_DEG = 89.9;
    private static final Pose SHOOT_ARRIVE  = DEG.of(28.75, 132.75, SHOOT_ARRIVE_HEADING_DEG);

    // 1. start -> garden, holding 270
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> shoot, turning 270 -> 89.9 counter-clockwise over the whole path
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, SHOOT_CONTROL, SHOOT_ARRIVE).linear(GARDEN, SHOOT_ARRIVE);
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

/* ===== sankalp_red_up_2_tip_park.pp_2.json (2026-12-25), the values used above =====
 *   startPoint (40.75, 8.75)  headingDeg 90 (display only - first path holds 270)
 *   Preload_to_Garden  end (5.75, 8.75)     control (24.80788933021594, 40.51396711151981)  linear 270 -> 270
 *   Garden_to_shoot    end (28.75, 132.75)  control (28.75, 32.75)    linear 270 -> 90, reverse
 *   shoot_to_flower    end (46.75, 127.75)  control (33.75, 95.75)    linear 90 -> 90
 *   flower_to_shoot    end (28.75, 132.75)  control (33.75, 95.75)    linear 90 -> 90, reverse
 *   shoot_to_park      end (11.75, 120.75)  line                      linear 90 -> 90, reverse
 *   robot 17.75 x 11.25 in
 * The piecewise segments in the JSON are not used (heading type is "linear" on every path).
 */
