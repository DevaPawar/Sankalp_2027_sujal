package org.firstinspires.ftc.teamcode.autopaths.redpaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/*
 * RED UP V3 - preload shot, garden pickup, shot, park (no flower).
 * From sankalp_red_up_2_tip_park.pp_3.json (Pedro visualizer, 2026-12-26); green path changed later in
 * sankalp_red_up_2_tip_park_v3.pp.json to a straight line to SHOOT (29.07, 128.28).
 *
 * Order: preloadToGarden -> gardenToShoot -> gardenHeadingChange -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. The JSON startPoint says 90, but its first path
 * holds 270, so the robot starts facing DOWN (270), front on the bottom wall.
 * NO heading change while driving: gardenToShoot holds 270 and stops at MID, the robot TURNS ON THE SPOT
 * to MID_TURNED (90, TurnCommand in the auto), then gardenHeadingChange holds 90.
 * MID_TURNED heading 89.9; the autos force the turn CLOCKWISE (TurnCommand.Direction.CW), so it can't flip.
 * At MID the turning robot (10.5 in corner radius) has ~12.5 in to the red wall and ~12.5 in to the hive.
 */

public class sankalp_red_up_2_tip_park_v3 {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START          = DEG.of(40.75,   8.75, 270);   // = shoot pose 1 (preloads -> red UP hive)
    public static final Pose GARDEN         = DEG.of( 5.75,   8.75, 270);
    public static final Pose MID            = DEG.of(23.00,  63.57, 270);   // end of gardenToShoot, the robot stops here
    public static final Pose SHOOT          = DEG.of(28, 127,  90);   // = shoot pose 2 (garden pollen -> red DOWN hive)
                                                                      // (was 29.07, 128.28; 28, 126 in "coordinate push")
    public static final Pose PARK           = DEG.of( 8.00, 120,  90);   // (was 8, 125)

    // Bezier control points (heading not used)
    public static final Pose GARDEN_CONTROL = DEG.of(24.81,  40.51, 0);   // start  -> garden
    public static final Pose MID_CONTROL    = DEG.of(23.72,  40.48, 0);   // garden -> mid

    // Turn on the spot at MID: 270 -> 89.9 (the autos force CLOCKWISE)
    public static final double MID_TURN_HEADING_DEG = 89.9;
    public static final Pose MID_TURNED     = DEG.of(23.00,  63.57, MID_TURN_HEADING_DEG);
    private static final Pose MID_90        = DEG.of(23.00,  63.57,  90);

    // 1. start -> garden, holding 270                          (JSON: Preload_to_Garden)
    public static Path preloadToGarden() {
        return Paths.curve(START, GARDEN_CONTROL, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> mid, holding 270 (back leading)             (JSON: Garden_to_shoot)
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, MID_CONTROL, MID).linear(GARDEN, MID);
    }

    //    (at MID: turn on the spot to MID_TURNED - TurnCommand in the auto, not a path)

    // 3. mid -> shoot, straight line, holding 90              (JSON: garden_heading_change)
    public static Path gardenHeadingChange() {
        return Paths.line(MID_90, SHOOT).linear(MID_90, SHOOT);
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
 *     -> changed (v3.pp.json): end (29.07, 128.28), no control point (line), 90 -> 90
 *     -> "coordinate push" 2026-12-26: end (28, 126); "disabled added": (28, 127)
 *   flower_to_shoot        end (8, 125)                                  line                                            constant 90
 *     -> "coordinate push" 2026-12-26: end (8, 120)
 * After the yellow path the auto NUDGES (NudgeCommand, not a path): 3 in back the way it came in
 * (to about (7.33, 11.30), same 270 heading) and in again, to pull stuck garden pollen into the intake.
 *   robot 17.75 x 11.25 in
 * On request (2026-12-26): no heading change while driving. Garden_to_shoot holds 270, turn on the spot at MID,
 * garden_heading_change holds 90.
 */
