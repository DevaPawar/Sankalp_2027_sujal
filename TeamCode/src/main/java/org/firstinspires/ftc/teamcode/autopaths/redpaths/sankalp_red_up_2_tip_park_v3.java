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
 * gardenHeadingChange: the JSON has 90 -> 90 there, while the robot arrives at MID facing 270. Taken
 * literally, the robot would snap 180 deg at the start of that path, and an exact 180 can turn either way.
 * So it turns smoothly 270 -> 89.9 over the whole path instead: 89.9 = counter-clockwise, through 0
 * (facing the hive halfway, 5 in clear of it). For clockwise (through 180, facing the red wall) use 90.1.
 */
public class sankalp_red_up_2_tip_park_v3 {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START          = DEG.of(40.75,   8.75, 270);   // = shoot pose 1 (preloads -> red UP hive)
    public static final Pose GARDEN         = DEG.of( 5.75,   8.75, 270);
    public static final Pose MID            = DEG.of(23.00,  63.57, 270);   // end of gardenToShoot, the robot stops here
    public static final Pose SHOOT          = DEG.of(22.06, 125.76,  90);   // = shoot pose 2 (garden pollen -> red DOWN hive)
    public static final Pose PARK           = DEG.of( 8.00, 125.00,  90);

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(24.81,  40.51, 0);   // start  -> garden
    public static final Pose MID_CONTROL    = DEG.of(23.72,  40.48, 0);   // garden -> mid
    public static final Pose SHOOT_CONTROL  = DEG.of(38.68,  85.88, 0);   // mid    -> shoot

    // Heading at the end of gardenHeadingChange (see the note above: 89.9 = counter-clockwise turn)
    public static final double SHOOT_ARRIVE_HEADING_DEG = 89.9;
    private static final Pose SHOOT_ARRIVE  = DEG.of(22.06, 125.76, SHOOT_ARRIVE_HEADING_DEG);

    // 1. start -> garden, holding 270                          (JSON: Preload_to_Garden)
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> mid, holding 270 (back leading)             (JSON: Garden_to_shoot)
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, MID_CONTROL, MID).linear(GARDEN, MID);
    }

    // 3. mid -> shoot, turning 270 -> 89.9 counter-clockwise   (JSON: garden_heading_change)
    public static Path gardenHeadingChange() {
        return Paths.curve(MID, SHOOT_CONTROL, SHOOT_ARRIVE).linear(MID, SHOOT_ARRIVE);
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
 */
