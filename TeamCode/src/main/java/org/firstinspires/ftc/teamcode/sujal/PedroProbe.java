package org.firstinspires.ftc.teamcode.sujal;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.Map;
import java.util.function.Supplier;

/*
 * PEDRO PROBE - reads values Pedro 3.0.2 already computed this loop, for the run log (sujal/RobotLogger).
 *
 * NO HARDWARE READS and no new objects per loop: only fields Pedro filled in during follower.update()
 * (private ones through reflection, looked up ONCE here). Anything not found -> NaN / null and is listed in
 * problems() (the log writes it at INIT), so a different Pedro version never crashes the auto.
 *
 *   hold target        Follower.holdPose                 (what HOLD / TurnCommand drives to)
 *   drive powers       Mecanum.drivePowers (fwd / strafe / turn asked), powerScale, wheelPowers[FL FR BL BR]
 *   Foresight debug    headingPower, headingFeedforward, normalFeedforward, driveVector, translationalVector
 *   localizer raw      x pod / y pod encoder position (ticks, before direction), navX heading Pedro used
 */
public class PedroProbe {

    private final Follower follower;
    private final Foresight foresight;
    private final StringBuilder problems = new StringBuilder();

    private Field holdPoseF, drivePowersF, powerScaleF, debugF, encPosF, imuHeadingF;
    private Object drivetrain, xEnc, yEnc, localizer;
    private double[] wheels;

    public PedroProbe(Follower follower) {
        this.follower = follower;
        this.foresight = follower.algorithm() instanceof Foresight ? (Foresight) follower.algorithm() : null;
        if (foresight == null) problems.append("algorithm is not Foresight; ");

        holdPoseF = field(Follower.class, "holdPose");
        drivetrain = follower.drivetrain;
        drivePowersF = field(drivetrain.getClass(), "drivePowers");
        powerScaleF = field(drivetrain.getClass(), "powerScale");
        Field wheelsF = field(drivetrain.getClass(), "wheelPowers");
        wheels = (double[]) get(wheelsF, drivetrain);
        if (foresight != null) debugF = field(Foresight.class, "debug");

        localizer = follower.localizer;
        xEnc = get(field(localizer.getClass(), "xPodEncoder"), localizer);
        yEnc = get(field(localizer.getClass(), "yPodEncoder"), localizer);
        if (xEnc != null) encPosF = field(xEnc.getClass(), "currentPosition");
        imuHeadingF = field(localizer.getClass(), "previousIMUOrientation");
    }

    public Foresight foresight() {
        return foresight;
    }

    /** Fields that were not found ("" = all good). */
    public String problems() {
        return problems.length() == 0 ? "" : problems.toString();
    }

    // ==================== per loop (cheap) ====================

    /** The pose HOLD drives to (TurnCommand / end of a path), or null. */
    public Pose holdPose() {
        return (Pose) get(holdPoseF, follower);
    }

    public DrivePowers drivePowers() {
        return (DrivePowers) get(drivePowersF, drivetrain);
    }

    public double powerScale() {
        return getDouble(powerScaleF, drivetrain);
    }

    /** 0 FL, 1 FR, 2 BL, 3 BR. */
    public double wheel(int i) {
        return wheels == null || i >= wheels.length ? Double.NaN : wheels[i];
    }

    public double xPodTicks() {
        return getDouble(encPosF, xEnc);
    }

    public double yPodTicks() {
        return getDouble(encPosF, yEnc);
    }

    /** navX heading (deg) as the localizer used it this loop. */
    public double imuDeg() {
        return Math.toDegrees(getDouble(imuHeadingF, localizer));
    }

    /** A number from Foresight's debug map (headingPower, headingFeedforward, normalFeedforward ...). */
    public double debug(String key) {
        Object v = debugValue(key);
        return v instanceof Number ? ((Number) v).doubleValue() : Double.NaN;
    }

    /** x (component 0) or y (1) of a vector in Foresight's debug map (driveVector, translationalVector). */
    public double debugVec(String key, int component) {
        Object v = debugValue(key);
        if (!(v instanceof Vector2D)) return Double.NaN;
        return component == 0 ? ((Vector2D) v).x() : ((Vector2D) v).y();
    }

    private Object debugValue(String key) {
        Object m = get(debugF, foresight);
        return m instanceof Map ? ((Map<?, ?>) m).get(key) : null;
    }

    // ==================== INIT only (slow) ====================

    /** Every ConfigVar of a Pedro config object as "name = value" lines (controllers opened up). */
    public static void dumpConfig(RobotLogger log, String name, Object config) {
        if (config == null) {
            log.comment(name + " = null");
            return;
        }
        for (Field f : config.getClass().getFields()) {
            if (Modifier.isStatic(f.getModifiers())) continue;
            try {
                Object v = f.get(config);
                if (v instanceof Supplier) v = ((Supplier<?>) v).get();
                log.comment(name + "." + f.getName() + " = " + describe(v, 0));
            } catch (Exception e) {
                log.comment(name + "." + f.getName() + " = ? (" + e.getClass().getSimpleName() + ")");
            }
        }
    }

    /** Readable value: numbers / text as is, Pedro objects with their fields (controller gains etc.). */
    public static String describe(Object v, int depth) {
        if (v == null) return "null";
        if (v instanceof Number || v instanceof Boolean || v instanceof CharSequence || v instanceof Enum) return v.toString();
        if (v instanceof Supplier && depth < 4) {
            try {
                return describe(((Supplier<?>) v).get(), depth + 1);
            } catch (Exception e) {
                return "supplier?";
            }
        }
        if (v instanceof Map) {
            StringBuilder b = new StringBuilder("{");
            for (Map.Entry<?, ?> e : ((Map<?, ?>) v).entrySet())
                b.append(describe(e.getKey(), depth + 1)).append(": ").append(describe(e.getValue(), depth + 1)).append("; ");
            return b.append('}').toString();
        }
        String cls = v.getClass().getName();
        if (depth >= 3 || !cls.startsWith("com.pedropathing")) return v.toString();
        if (cls.startsWith("com.pedropathing.math")) return v.toString();
        StringBuilder b = new StringBuilder(v.getClass().getSimpleName()).append('(');
        for (Class<?> c = v.getClass(); c != null && c != Object.class; c = c.getSuperclass()) {
            for (Field f : c.getDeclaredFields()) {
                if (Modifier.isStatic(f.getModifiers())) continue;
                try {
                    f.setAccessible(true);
                    b.append(f.getName()).append('=').append(describe(f.get(v), depth + 1)).append(' ');
                } catch (Exception e) {
                    b.append(f.getName()).append("=? ");
                }
            }
        }
        return b.append(')').toString();
    }

    // ==================== reflection helpers ====================

    private Field field(Class<?> c, String name) {
        for (Class<?> k = c; k != null && k != Object.class; k = k.getSuperclass()) {
            try {
                Field f = k.getDeclaredField(name);
                f.setAccessible(true);
                return f;
            } catch (Exception ignored) {
            }
        }
        problems.append(c.getSimpleName()).append('.').append(name).append(" not found; ");
        return null;
    }

    private static Object get(Field f, Object o) {
        if (f == null || o == null) return null;
        try {
            return f.get(o);
        } catch (Exception e) {
            return null;
        }
    }

    private static double getDouble(Field f, Object o) {
        if (f == null || o == null) return Double.NaN;
        try {
            return f.getDouble(o);
        } catch (Exception e) {
            return Double.NaN;
        }
    }
}
