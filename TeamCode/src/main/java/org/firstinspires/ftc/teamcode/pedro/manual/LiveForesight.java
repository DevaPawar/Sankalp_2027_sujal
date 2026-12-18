package org.firstinspires.ftc.teamcode.pedro.manual;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/*
 * LIVE FORESIGHT CONFIG - Foresight Manual Tuner (docs/Foresight_Manual_Tuner_Plan.md, 2026-12-07)
 *
 * Every Foresight number as a Dashboard field ("LiveForesight"). The manual tuner OpModes build their Follower
 * with create(hardwareMap): controllers read these fields every loop and apply() copies the rest into the config
 * every loop, so a Dashboard change acts at once, also in the middle of a path.
 *   Exception: NATURAL_*_DECEL is copied by Foresight when it is made -> restart the OpMode after changing it
 *   (only used when a deceleration constraint is set, which our autos do not do).
 *
 * Start values = pedro/Constants.foresightConfig on 2026-12-07. Dashboard changes are LOST on restart:
 * when a value is good, copy constantsBlock() (shown on telemetry / written to the log) into Constants.
 * USE_CONSTANTS = true -> the OpModes use Constants.foresightConfig exactly as the autos do (baseline check).
 */
@Config
public class LiveForesight {

    public static boolean USE_CONSTANTS = false;   // true = Constants.foresightConfig, these fields ignored

    // ---- translational (piecewise P: SECONDARY below TRANS_BREAK_IN, PRIMARY at / above it) ----
    public static double FWD_TRANS_PRIMARY = 0.3263316382683804;
    public static double FWD_TRANS_SECONDARY = 0.12057082059819825;
    public static double STRAFE_TRANS_PRIMARY = 0.921945322674138;
    public static double STRAFE_TRANS_SECONDARY = 0.34063416189536594;
    public static double TRANS_BREAK_IN = 2.5;

    // ---- drive feedforward (power = kV x target velocity) ----
    public static double COAST_KV = 0.011222512172644947;
    public static double BRAKE_KV = 0.009539135346748205;

    // ---- heading ----
    public static double HEADING_KP = 1.427507960110867;
    public static double HEADING_KS = 0.0;                       // static feedforward (config default 0)
    public static double HEADING_BRAKE_LINEAR = 0.010355965845673146;
    public static double HEADING_BRAKE_QUADRATIC = -1.561055102567542E-4;   // negative = bad fit (see plan doc)

    // ---- predicted braking distance d = L*v + Q*v*|v| (inches, in/s) ----
    public static double FWD_BRAKE_LINEAR = 0.033390492480999366;
    public static double STRAFE_BRAKE_LINEAR = 0.03893953187624975;
    public static double FWD_BRAKE_QUADRATIC = 0.004443865887461795;
    public static double STRAFE_BRAKE_QUADRATIC = 0.003633382394779894;

    // ---- robot limits ----
    public static double MAX_FWD_VELOCITY = 80.11477811768587;
    public static double MAX_STRAFE_VELOCITY = 53.946552941836174;
    public static double NATURAL_FWD_DECEL = 36.555851753489925;     // restart the OpMode after a change
    public static double NATURAL_STRAFE_DECEL = 77.4910038583609;    // restart the OpMode after a change

    // ---- behaviour (library defaults, the auto tuner never sets these) ----
    public static double BRAKE_AGGRESSION = 1.0;         // < 1 = stop earlier (less overshoot), > 1 = later
    public static double MAX_BRAKING_POWER = 0.2;        // max reverse power while braking
    public static double HOLD_TRANS_SCALING = 0.45;
    public static double HOLD_HEADING_SCALING = 0.35;
    public static double HEADING_DRIVE_RATIO = 0.5;
    public static double TRANS_DEVIATION_TOL_IN = 2.5;
    public static double HEADING_DEVIATION_TOL_DEG = 11.25;

    /** A Follower for the manual tuner: Constants localizer + drivetrain, live (or Constants) Foresight. */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(Constants.localizer(hardwareMap), Constants.drivetrain(hardwareMap), algorithm());
    }

    public static Foresight algorithm() {
        if (USE_CONSTANTS) return new Foresight(Constants.foresightConfig);
        return new Foresight(new ForesightConfig(c -> {
            // controllers read the static fields on every call -> live
            c.forwardTranslational.set((target, error) ->
                    (Math.abs(error) >= TRANS_BREAK_IN ? FWD_TRANS_PRIMARY : FWD_TRANS_SECONDARY) * error);
            c.strafeTranslational.set((target, error) ->
                    (Math.abs(error) >= TRANS_BREAK_IN ? STRAFE_TRANS_PRIMARY : STRAFE_TRANS_SECONDARY) * error);
            c.coast.set(Controller.proportionalFeedforward(() -> COAST_KV));
            c.brake.set(Controller.proportionalFeedforward(() -> BRAKE_KV));
            c.headingFeedback.set(Controller.proportional(() -> HEADING_KP));
            c.headingStaticFF.set(Controller.staticFeedforward(() -> HEADING_KS));
            c.naturalForwardDeceleration.set(NATURAL_FWD_DECEL);
            c.naturalStrafeDeceleration.set(NATURAL_STRAFE_DECEL);
            copyValues(c);
        }));
    }

    /** Copy the Dashboard values into the follower's config. Call once per loop (does nothing with USE_CONSTANTS). */
    public static void apply(Follower follower) {
        if (USE_CONSTANTS || !(follower.algorithm() instanceof Foresight)) return;
        copyValues(((Foresight) follower.algorithm()).config);
    }

    private static void copyValues(ForesightConfig c) {
        c.headingBrakeCoefficients.set(Vector2D.cartesian(HEADING_BRAKE_LINEAR, HEADING_BRAKE_QUADRATIC));
        c.linearBrakeCoefficients.set(Matrix.diag(FWD_BRAKE_LINEAR, STRAFE_BRAKE_LINEAR));
        c.quadraticBrakeCoefficients.set(Matrix.diag(FWD_BRAKE_QUADRATIC, STRAFE_BRAKE_QUADRATIC));
        c.maxAchievableForwardVelocity.set(MAX_FWD_VELOCITY);
        c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY);
        c.brakeAggression.set(BRAKE_AGGRESSION);
        c.maxBrakingPower.set(MAX_BRAKING_POWER);
        c.holdPointTranslationalScaling.set(HOLD_TRANS_SCALING);
        c.holdPointHeadingScaling.set(HOLD_HEADING_SCALING);
        c.headingDriveRatio.set(HEADING_DRIVE_RATIO);
        c.translationalDeviationTolerance.set(TRANS_DEVIATION_TOL_IN);
        c.headingDeviationTolerance.set(Math.toRadians(HEADING_DEVIATION_TOL_DEG));
    }

    public static String source() {
        return USE_CONSTANTS ? "Constants.foresightConfig" : "LiveForesight (Dashboard)";
    }

    /** Paste-ready Constants.foresightConfig block with the current live values. */
    public static String constantsBlock() {
        StringBuilder s = new StringBuilder();
        s.append("public static ForesightConfig foresightConfig = new ForesightConfig(\n        c -> {\n");
        s.append(f("            Controller primaryTranslationalForward = Controller.proportional(%s);\n", FWD_TRANS_PRIMARY));
        s.append(f("            Controller secondaryTranslationalForward = Controller.proportional(%s);\n", FWD_TRANS_SECONDARY));
        s.append(f("            Controller primaryTranslationalLateral = Controller.proportional(%s);\n", STRAFE_TRANS_PRIMARY));
        s.append(f("            Controller secondaryTranslationalLateral = Controller.proportional(%s);\n\n", STRAFE_TRANS_SECONDARY));
        s.append(f("            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(%s, primaryTranslationalForward));\n", TRANS_BREAK_IN));
        s.append(f("            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(%s, primaryTranslationalLateral));\n\n", TRANS_BREAK_IN));
        s.append(f("            c.coast.set(Controller.proportionalFeedforward(%s));\n", COAST_KV));
        s.append(f("            c.brake.set(Controller.proportionalFeedforward(%s));\n\n", BRAKE_KV));
        s.append(f("            c.headingFeedback.set(Controller.proportional(%s));\n", HEADING_KP));
        if (HEADING_KS != 0) s.append(f("            c.headingStaticFF.set(Controller.staticFeedforward(%s));\n", HEADING_KS));
        s.append(f("            c.headingBrakeCoefficients.set(Vector2D.cartesian(%s, %s));\n\n", HEADING_BRAKE_LINEAR, HEADING_BRAKE_QUADRATIC));
        s.append(f("            c.linearBrakeCoefficients.set(Matrix.diag(%s, %s));\n", FWD_BRAKE_LINEAR, STRAFE_BRAKE_LINEAR));
        s.append(f("            c.quadraticBrakeCoefficients.set(Matrix.diag(%s, %s));\n\n", FWD_BRAKE_QUADRATIC, STRAFE_BRAKE_QUADRATIC));
        s.append(f("            c.maxAchievableForwardVelocity.set(%s);\n", MAX_FWD_VELOCITY));
        s.append(f("            c.maxAchievableStrafeVelocity.set(%s);\n", MAX_STRAFE_VELOCITY));
        s.append(f("            c.naturalForwardDeceleration.set(%s);\n", NATURAL_FWD_DECEL));
        s.append(f("            c.naturalStrafeDeceleration.set(%s);\n", NATURAL_STRAFE_DECEL));
        // behaviour values: only written when changed from the library default
        if (BRAKE_AGGRESSION != 1.0) s.append(f("            c.brakeAggression.set(%s);\n", BRAKE_AGGRESSION));
        if (MAX_BRAKING_POWER != 0.2) s.append(f("            c.maxBrakingPower.set(%s);\n", MAX_BRAKING_POWER));
        if (HOLD_TRANS_SCALING != 0.45) s.append(f("            c.holdPointTranslationalScaling.set(%s);\n", HOLD_TRANS_SCALING));
        if (HOLD_HEADING_SCALING != 0.35) s.append(f("            c.holdPointHeadingScaling.set(%s);\n", HOLD_HEADING_SCALING));
        if (HEADING_DRIVE_RATIO != 0.5) s.append(f("            c.headingDriveRatio.set(%s);\n", HEADING_DRIVE_RATIO));
        if (TRANS_DEVIATION_TOL_IN != 2.5) s.append(f("            c.translationalDeviationTolerance.set(%s);\n", TRANS_DEVIATION_TOL_IN));
        if (HEADING_DEVIATION_TOL_DEG != 11.25) s.append(f("            c.headingDeviationTolerance.set(Math.toRadians(%s));\n", HEADING_DEVIATION_TOL_DEG));
        s.append("        }\n);");
        return s.toString();
    }

    private static String f(String format, Object... args) {
        return String.format(Locale.US, format, args);
    }
}
