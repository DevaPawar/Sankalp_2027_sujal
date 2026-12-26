package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED UP V3 - preload shot, garden pickup, shot, park (no flower).
 * From sankalp_red_up_2_tip_park.pp_3.json (Pedro visualizer, 2026-12-26).
 *
 * Order: preloadToGarden -> gardenToShoot -> gardenHeadingChange -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. The JSON startPoint says 90, but its first path
 * holds 270, so the robot starts facing DOWN (270), front on the bottom wall.
 * The 270 -> 90 heading change is on gardenToShoot (garden -> MID), smoothly over the whole path, and
 * gardenHeadingChange then holds 90. 89.9 = counter-clockwise turn, through 0 (an exact 180 could turn
 * either way). For clockwise (through 180, facing the red wall halfway) use 90.1.
 * Wall check (ideal follower): turning from the very start leaves ~0.4 in between a robot corner and the
 * red wall just after the garden (holding 270 for the first 10 % of the path would leave ~1.2 in).
 */
public class sankalp_red_up_2_tip_park_v3 {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START          = DEG.of(40.75,   8.75, 270);   // = shoot pose 1 (preloads -> red UP hive)
    public static final Pose GARDEN         = DEG.of( 5.75,   8.75, 270);
    public static final Pose MID            = DEG.of(23.00,  63.57,  90);   // end of gardenToShoot, the robot stops here
    public static final Pose SHOOT          = DEG.of(22.06, 125.76,  90);   // = shoot pose 2 (garden pollen -> red DOWN hive)
    public static final Pose PARK           = DEG.of( 8.00, 125.00,  90);

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(24.81,  40.51, 0);   // start  -> garden
    public static final Pose MID_CONTROL    = DEG.of(23.72,  40.48, 0);   // garden -> mid
    public static final Pose SHOOT_CONTROL  = DEG.of(38.68,  85.88, 0);   // mid    -> shoot

    // Heading at the end of gardenToShoot (see the note above: 89.9 = counter-clockwise turn)
    public static final double MID_ARRIVE_HEADING_DEG = 89.9;
    private static final Pose MID_ARRIVE    = DEG.of(23.00,  63.57, MID_ARRIVE_HEADING_DEG);

    // 1. start -> garden, holding 270                          (JSON: Preload_to_Garden)
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> mid, turning 270 -> 89.9 counter-clockwise  (JSON: Garden_to_shoot)
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, MID_CONTROL, MID_ARRIVE).linear(GARDEN, MID_ARRIVE);
    }

    // 3. mid -> shoot, holding 90                              (JSON: garden_heading_change)
    public static Path gardenHeadingChange() {
        return Paths.curve(MID, SHOOT_CONTROL, SHOOT).linear(MID, SHOOT);
    }

    // 4. shoot -> park, holding 90 (strafes left)              (JSON: flower_to_shoot)
    public static Path shootToPark() {
        return Paths.line(SHOOT, PARK).linear(SHOOT, PARK);
    }
}

/* ===== sankalp_red_up_2_tip_park.pp_3.json (2026-12-26), the values used above (rounded to 0.01 in) =====
 *   startPoint (40.75, 8.75)  headingDeg 90 (display only - first path holds 270)
 *   Preload_to_Garden      end (5.75, 8.75)                              control (24.80788933021594, 40.51396711151981)  linear 270 -> 270
 *   Garden_to_shoot        end (23.000147763206844, 63.57221673874628)   control (23.71889163062686, 40.476338239397315) constant 270
 *   garden_heading_change  end (22.062161255254992, 125.76305247664475)  control (38.67562764471028, 85.87912710623974)  linear 90 -> 90, reverse
 *   flower_to_shoot        end (8, 125)                                  line                                            constant 90
 *   robot 17.75 x 11.25 in
 * Heading change moved to Garden_to_shoot on request (2026-12-26): 270 -> 89.9 there, garden_heading_change holds 90.
 */
