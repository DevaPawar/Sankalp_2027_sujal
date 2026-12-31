package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTurret.*;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/*
 * TURRET SUBSYSTEM 5 (TeleOp 5 + TurretCalibration). Same aim math as TurretSubsystem (TeleOp 3), with:
 *   - its own calibration (GlobalsTurret T5_*), so TeleOp 1 / 3 / 4 and the autos never change
 *   - driver nudge (GP2 dpad) + a saved trim per hive (GP2 X)
 *   - filtered hive distance for the speed / hood table
 *   - if anything else moved the turret (BACK / init sequence sets TURRET_V1_POS), the aim is sent again at once
 *     (it compares RobotHardware.turretPos with its own last write) - the TeleOp 3 BACK bug
 *
 * ANGLES: degrees from the robot FRONT, counter-clockwise + (seen from above): 90 left, 180 back, 270 right.
 * Servo map: piecewise straight lines through T5_SERVO_LEFT_90 / _BACK / _RIGHT_90 (own slope each side).
 * Reachable arc = T5_SERVO_MIN .. T5_SERVO_MAX. A goal outside it (front dead zone) -> nearest end, atLimit = true.
 * Goals: GlobalsTeleOp RED_/BLUE_ UP/DOWN hive points (the same ones TeleOp 3 + the auto turret math use).
 */
public class TurretSubsystem5 extends SubsystemBase {

    public enum GoalMode { AUTO, FORCE_UP, FORCE_DOWN }
    public enum Hive { UP, DOWN }

    private final RobotHardware robot;

    public boolean tracking = false;
    public GoalMode goalMode = GoalMode.AUTO;
    public double nudgeDeg = 0;          // driver nudge (this run only), + = left

    // results (telemetry / log)
    public Hive activeHive = Hive.DOWN;
    public double goalX, goalY;
    public double distance = Double.NaN;          // pivot -> goal, raw (in)
    public double distanceFiltered = Double.NaN;  // for the tables
    public double wantedDeg = Double.NaN;         // aim incl. trims + nudge, before limits
    public double commandedDeg = Double.NaN;      // after limits
    public double servoPos = Double.NaN;          // last position sent
    public boolean atLimit = false;
    public boolean badPose = false;

    private double lastWrite = Double.NaN;
    private double lastHeading = Double.NaN;

    public TurretSubsystem5(RobotHardware robot) {
        this.robot = robot;
    }

    // ==================== every loop ====================

    /** Call every loop with follower.pose(), after follower.update(). Writes only while tracking. */
    public void update(Pose pose) {
        double x = pose.x(), y = pose.y(), h = pose.heading();
        badPose = Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(h)
                || (!Double.isNaN(lastHeading) && Math.abs(wrapRad(h - lastHeading)) > T5_MAX_HEADING_JUMP);
        if (!Double.isNaN(h)) lastHeading = h;
        if (badPose) return;

        switch (goalMode) {
            case FORCE_UP:   activeHive = Hive.UP; break;
            case FORCE_DOWN: activeHive = Hive.DOWN; break;
            default:         activeHive = nearestIsUp(x, y) ? Hive.UP : Hive.DOWN; break;
        }
        double[] g = hive(activeHive == Hive.UP);
        goalX = g[0];
        goalY = g[1];

        distance = distanceToGoal(pose, goalX, goalY);
        double a = Range.clip(T5_DIST_FILTER, 0, 1);
        distanceFiltered = Double.isNaN(distanceFiltered) ? distance : distanceFiltered + a * (distance - distanceFiltered);

        wantedDeg = to360(aimDeg(pose, goalX, goalY) + hiveTrim() + nudgeDeg);
        commandedDeg = clampDeg(wantedDeg);
        atLimit = Math.abs(wrapDeg(commandedDeg - wantedDeg)) > 1e-6;

        if (tracking) write(degToPos(commandedDeg));
    }

    /** After follower.setPose(): a reset is a legal heading jump; the distance filter starts again. */
    public void poseWasReset() {
        lastHeading = Double.NaN;
        distanceFiltered = Double.NaN;
    }

    /** Something else moved the turret (BACK / init sequence): send the aim again on the next update. */
    public void forceRewrite() {
        lastWrite = Double.NaN;
    }

    // ==================== driver ====================

    public void setTracking(boolean on) {
        tracking = on;
        lastWrite = Double.NaN;
        if (!on) toBack();
    }

    /** Tracking OFF, turret straight back (180 deg). */
    public void toBack() {
        tracking = false;
        lastWrite = Double.NaN;
        write(degToPos(clampDeg(180)));
    }

    /** Tracking OFF, servo straight to a position (calibration). */
    public void setServo(double pos) {
        tracking = false;
        lastWrite = Double.NaN;
        write(pos);
    }

    public void cycleGoalMode() {
        goalMode = GoalMode.values()[(goalMode.ordinal() + 1) % GoalMode.values().length];
    }

    /** The saved trim of the hive aimed at now (0 if T5_USE_HIVE_TRIM is false). */
    public double hiveTrim() {
        if (!T5_USE_HIVE_TRIM) return 0;
        boolean red = RobotHardware.isRed(), up = activeHive == Hive.UP;
        if (red) return up ? T5_RED_UP_TRIM : T5_RED_DOWN_TRIM;
        return up ? T5_BLUE_UP_TRIM : T5_BLUE_DOWN_TRIM;
    }

    /** Adds the nudge to the active hive's trim and sets the nudge back to 0 (aim stays the same). */
    public boolean saveNudgeToHive() {
        if (!T5_USE_HIVE_TRIM || !tracking) return false;
        boolean red = RobotHardware.isRed(), up = activeHive == Hive.UP;
        if (red && up) T5_RED_UP_TRIM += nudgeDeg;
        else if (red) T5_RED_DOWN_TRIM += nudgeDeg;
        else if (up) T5_BLUE_UP_TRIM += nudgeDeg;
        else T5_BLUE_DOWN_TRIM += nudgeDeg;
        nudgeDeg = 0;
        return true;
    }

    // ==================== aim math (static) ====================

    /** The current alliance's UP (true) or DOWN (false) hive {x, y} (GlobalsTeleOp hive points). */
    public static double[] hive(boolean up) {
        boolean red = RobotHardware.isRed();
        if (up) return red ? new double[]{GlobalsTeleOp.RED_UP_X, GlobalsTeleOp.RED_UP_Y}
                           : new double[]{GlobalsTeleOp.BLUE_UP_X, GlobalsTeleOp.BLUE_UP_Y};
        return red ? new double[]{GlobalsTeleOp.RED_DOWN_X, GlobalsTeleOp.RED_DOWN_Y}
                   : new double[]{GlobalsTeleOp.BLUE_DOWN_X, GlobalsTeleOp.BLUE_DOWN_Y};
    }

    public static boolean nearestIsUp(double x, double y) {
        double[] up = hive(true), down = hive(false);
        return Math.hypot(up[0] - x, up[1] - y) <= Math.hypot(down[0] - x, down[1] - y);
    }

    /** Turret pivot on the field (in). */
    public static double[] pivot(Pose pose) {
        double h = pose.heading(), c = Math.cos(h), s = Math.sin(h);
        return new double[]{
                pose.x() + T5_PIVOT_FORWARD * c - T5_PIVOT_LEFT * s,
                pose.y() + T5_PIVOT_FORWARD * s + T5_PIVOT_LEFT * c};
    }

    /** Turret angle to (gx, gy): deg from the robot front, CCW +, 0..360, incl. T5_TRIM_DEG (no hive trim / nudge). */
    public static double aimDeg(Pose pose, double gx, double gy) {
        double[] p = pivot(pose);
        return to360(Math.toDegrees(Math.atan2(gy - p[1], gx - p[0]) - pose.heading()) + T5_TRIM_DEG);
    }

    public static double distanceToGoal(Pose pose, double gx, double gy) {
        double[] p = pivot(pose);
        return Math.hypot(gx - p[0], gy - p[1]);
    }

    /** Turret degrees -> servo position (piecewise around the back). */
    public static double degToPos(double deg) {
        deg = to360(deg);
        if (deg <= 180) return T5_SERVO_BACK + (180 - deg) / 90.0 * (T5_SERVO_LEFT_90 - T5_SERVO_BACK);
        return T5_SERVO_BACK + (deg - 180) / 90.0 * (T5_SERVO_RIGHT_90 - T5_SERVO_BACK);
    }

    /** Servo position -> turret degrees (inverse of degToPos). */
    public static double posToDeg(double pos) {
        boolean leftSide = (T5_SERVO_LEFT_90 - T5_SERVO_BACK) * (pos - T5_SERVO_BACK) >= 0;
        if (leftSide) return 180 - (pos - T5_SERVO_BACK) / (T5_SERVO_LEFT_90 - T5_SERVO_BACK) * 90.0;
        return 180 + (pos - T5_SERVO_BACK) / (T5_SERVO_RIGHT_90 - T5_SERVO_BACK) * 90.0;
    }

    public static double leftLimitDeg() {
        return Math.min(posToDeg(T5_SERVO_MIN), posToDeg(T5_SERVO_MAX));
    }

    public static double rightLimitDeg() {
        return Math.max(posToDeg(T5_SERVO_MIN), posToDeg(T5_SERVO_MAX));
    }

    /** Inside the reachable arc (it may go below 0 / above 360); outside -> the nearer end. */
    public static double clampDeg(double deg) {
        double lo = leftLimitDeg(), hi = rightLimitDeg();
        for (double d : new double[]{deg, deg - 360, deg + 360}) {
            if (d >= lo && d <= hi) return d;
        }
        return Math.abs(wrapDeg(deg - lo)) <= Math.abs(wrapDeg(deg - hi)) ? lo : hi;
    }

    public static double to360(double deg) {
        double d = deg % 360.0;
        return d < 0 ? d + 360.0 : d;
    }

    public static double wrapDeg(double d) {
        d = to360(d);
        return d > 180 ? d - 360 : d;
    }

    private static double wrapRad(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private void write(double pos) {
        double lo = Math.min(T5_SERVO_MIN, T5_SERVO_MAX), hi = Math.max(T5_SERVO_MIN, T5_SERVO_MAX);
        pos = Range.clip(pos, lo, hi);
        // skip tiny moves - unless something else (init sequence / BACK) moved the turret since our last write
        boolean movedByOther = robot.turretPos != lastWrite;
        if (!movedByOther && !Double.isNaN(lastWrite) && Math.abs(pos - lastWrite) < T5_WRITE_TOL) return;
        robot.setTurret(pos);
        lastWrite = pos;
        servoPos = pos;
    }

    // ==================== speed / hood table ====================

    private static final double[] D = new double[6], V = new double[6], H = new double[6];

    private static int fillTable() {
        D[0] = T5_DIST_1; V[0] = T5_VEL_1; H[0] = T5_HOOD_1;
        D[1] = T5_DIST_2; V[1] = T5_VEL_2; H[1] = T5_HOOD_2;
        D[2] = T5_DIST_3; V[2] = T5_VEL_3; H[2] = T5_HOOD_3;
        D[3] = T5_DIST_4; V[3] = T5_VEL_4; H[3] = T5_HOOD_4;
        D[4] = T5_DIST_5; V[4] = T5_VEL_5; H[4] = T5_HOOD_5;
        D[5] = T5_DIST_6; V[5] = T5_VEL_6; H[5] = T5_HOOD_6;
        return Math.max(2, Math.min(6, T5_TABLE_POINTS));
    }

    /** Flywheel speed for a distance (table + T5_VEL_TRIM). */
    public static double tableVelocity(double dist) {
        int n = fillTable();
        return Math.max(0, interpolate(D, V, n, dist) + T5_VEL_TRIM);
    }

    /** Hood position for a distance. */
    public static double tableHood(double dist) {
        int n = fillTable();
        return Range.clip(interpolate(D, H, n, dist), 0, 1);
    }

    private static double interpolate(double[] xs, double[] ys, int n, double x) {
        if (Double.isNaN(x)) return ys[0];
        if (x <= xs[0]) return ys[0];
        for (int i = 1; i < n; i++) {
            if (x <= xs[i]) {
                double span = xs[i] - xs[i - 1];
                if (span <= 0) return ys[i];
                return ys[i - 1] + (x - xs[i - 1]) / span * (ys[i] - ys[i - 1]);
            }
        }
        return ys[n - 1];
    }
}
