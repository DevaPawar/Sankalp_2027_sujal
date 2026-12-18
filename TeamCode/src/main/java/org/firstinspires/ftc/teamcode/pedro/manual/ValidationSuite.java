package org.firstinspires.ftc.teamcode.pedro.manual;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.autopaths.redpaths.sankalp_red_up_2_tip_park;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/*
 * M8  FORESIGHT MANUAL - VALIDATION SUITE   (step 8 of docs/Foresight_Manual_Tuner_Plan.md)
 *
 * Runs one test path out and back REPEATS times and measures every leg:
 *   arrival error  = when the path ends (follower switches to HOLD)
 *   settled error  = once the robot has stopped (speed < 1 in/s and turn < 2 deg/s for 0.25 s, max SETTLE_MAX_S)
 *   max cross-track error while following, leg time, settle time, battery voltage
 * PASS (per leg) = settled error <= PASS_IN (0.5 in) and <= PASS_DEG (1 deg).
 * Errors are from the LOCALIZER - run M0 Drift Check first. For the FIELD tests also tape-measure the real end pose.
 *
 * INIT (gamepad 1):  dpad up / down = test,  dpad left / right = repeats,
 *                    X = config: LiveForesight (Dashboard) <-> Constants.foresightConfig (exactly as the autos)
 * RUN:  B = abort (summary stays until STOP).  Dashboard: graphs + robot (blue) / target (green) on the field.
 * Results: telemetry + /sdcard/FIRST/foresight/Validation_*  (_results.csv per leg + summary, _config.txt)
 *
 * Tests 1-5 start wherever the robot is (pose 0, facing +x) - leave ~5 ft of room in front and to the left.
 * FIELD tests (real field): test 6 starts on red up START (28.75, 8.75, 270), test 7 on GARDEN (5.75, 8.75, 270).
 *   They run the real auto path out, then the same curve back (back leg turns first, then drives).
 */
@Config
@TeleOp(name = "M8 Validation Suite", group = "Foresight Manual")
public class ValidationSuite extends LinearOpMode {

    public static int REPEATS = 5;
    public static double PASS_IN = 0.5, PASS_DEG = 1.0;
    public static double LEG_TIMEOUT_S = 8.0;      // path not finished by then -> leg FAILS (timeout)
    public static double SETTLE_MAX_S = 2.0;       // not stopped by then -> measured anyway, marked "not settled"
    public static double SETTLE_SPEED = 1.0;       // in/s
    public static double SETTLE_TURN_DEG = 2.0;    // deg/s
    public static double SETTLE_HOLD_S = 0.25;
    public static double PAUSE_S = 0.5;            // between legs (holding)
    public static double DISTANCE = 48;            // tests 1-5 size (in)

    private static final String[] TESTS = {
            "1 Forward line",
            "2 Strafe line",
            "3 Diagonal line",
            "4 Line + turn 90 deg",
            "5 Curve (fwd + left)",
            "6 FIELD red up: start -> garden",
            "7 FIELD red up: garden -> shoot (with 180 turn)",
    };

    private Follower follower;
    private Foresight foresight;
    private RunLogger log;
    private final ElapsedTime runTime = new ElapsedTime();
    private String test;
    private int testIndex = 0;
    private double fieldOffset = 0;
    private boolean aborted = false;
    private final Gamepad cur = new Gamepad(), prev = new Gamepad();

    // results
    private final List<Double> settledDist = new ArrayList<>(), settledDeg = new ArrayList<>();
    private int legs = 0, passes = 0;
    private double worstCross = 0, totalLegTime = 0;
    private String lastLeg = "-";

    @Override
    public void runOpMode() {
        log = new RunLogger(hardwareMap, "Validation",
                "t,test,leg,mode,x,y,heading_deg,target_x,target_y,target_heading_deg,cross_track_in,heading_err_deg,"
                        + "speed,turn_deg_s,target_velocity,braking,voltage",
                "test,rep,leg,arrival_in,arrival_deg,settled_in,settled_deg,max_cross_track_in,leg_s,settle_s,settled,voltage,config,pass");

        while (opModeInInit()) {
            prev.copy(cur);
            cur.copy(gamepad1);
            if (cur.dpad_down && !prev.dpad_down) testIndex = (testIndex + 1) % TESTS.length;
            if (cur.dpad_up && !prev.dpad_up) testIndex = (testIndex + TESTS.length - 1) % TESTS.length;
            if (cur.dpad_right && !prev.dpad_right) REPEATS++;
            if (cur.dpad_left && !prev.dpad_left) REPEATS--;
            REPEATS = Range.clip(REPEATS, 1, 20);
            if (cur.x && !prev.x) LiveForesight.USE_CONSTANTS = !LiveForesight.USE_CONSTANTS;

            telemetry.addLine("M8 VALIDATION SUITE  dpad up/down test, left/right repeats, X config");
            for (int i = 0; i < TESTS.length; i++) telemetry.addLine((i == testIndex ? " >> " : "    ") + TESTS[i]);
            telemetry.addData("Repeats", "%d x (out + back = %d legs)", REPEATS, 2 * REPEATS);
            telemetry.addData("Config", LiveForesight.source());
            telemetry.addData("Pass", "settled <= %.2f in and <= %.1f deg", PASS_IN, PASS_DEG);
            telemetry.addData("Battery", "%.2f V%s", log.readVoltage(), log.voltage() < 12.5 ? "  << CHARGE / SWAP" : "");
            telemetry.addLine(testIndex == 5 ? "FIELD TEST: robot on red up START (28.75, 8.75) facing 270"
                    : testIndex == 6 ? "FIELD TEST: robot on red up GARDEN (5.75, 8.75) facing 270"
                    : "Robot anywhere, ~5 ft clear in front and to the left");
            telemetry.addData("Log", log.fileStatus());
            telemetry.update();
        }
        if (isStopRequested()) {
            log.close();
            return;
        }

        test = TESTS[testIndex];
        follower = LiveForesight.create(hardwareMap);
        foresight = (Foresight) follower.algorithm();
        log.writeText("config", "test: " + test + "\nconfig: " + LiveForesight.source() + "\n\n" + LiveForesight.constantsBlock());

        Path[] legsOutBack = buildPaths(testIndex);
        follower.setPose(legsOutBack[0].get(0));
        follower.update();
        runTime.reset();

        for (int rep = 1; rep <= REPEATS && opModeIsActive() && !aborted; rep++) {
            runLeg(legsOutBack[0], rep, "out");
            if (!opModeIsActive() || aborted) break;
            runLeg(legsOutBack[1], rep, "back");
        }

        follower.stop();
        follower.update();
        writeSummary();
        while (opModeIsActive()) {
            telemetry.addLine(aborted ? "ABORTED - summary (STOP to exit)" : "DONE - summary (STOP to exit)");
            showSummary();
            telemetry.update();
            idle();
        }
        log.close();
    }

    // ==================== one leg ====================

    private void runLeg(Path path, int rep, String leg) {
        Pose end = path.endPose();
        follower.follow(path);
        ElapsedTime legTimer = new ElapsedTime();
        double maxCross = 0;
        Pose arrival = null;
        double legTime = Double.NaN;

        // follow until the path ends (follower goes to HOLD)
        while (opModeIsActive() && !checkAbort()) {
            loopOnce(rep, leg, end);
            if (follower.following()) {
                maxCross = Math.max(maxCross, Math.abs(foresight.translationalError()));
            } else {
                arrival = follower.pose();
                legTime = legTimer.seconds();
                break;
            }
            if (legTimer.seconds() > LEG_TIMEOUT_S) break;
            status(rep, leg, "following", legTimer.seconds());
        }
        if (aborted || !opModeIsActive()) return;

        if (arrival == null) {   // timeout
            follower.hold(follower.pose());
            recordLeg(rep, leg, null, follower.pose(), end, maxCross, legTimer.seconds(), Double.NaN, false, true);
            pause(rep, leg, end);
            return;
        }

        // settle (follower holds the end pose)
        ElapsedTime settleTimer = new ElapsedTime(), stillTimer = new ElapsedTime();
        boolean still = false, settled = false;
        while (opModeIsActive() && !checkAbort()) {
            loopOnce(rep, leg, end);
            Twist tw = follower.twist();
            boolean stoppedNow = Math.hypot(tw.vx, tw.vy) < SETTLE_SPEED && Math.abs(Math.toDegrees(tw.omega)) < SETTLE_TURN_DEG;
            if (stoppedNow && !still) stillTimer.reset();
            still = stoppedNow;
            if (still && stillTimer.seconds() >= SETTLE_HOLD_S) {
                settled = true;
                break;
            }
            if (settleTimer.seconds() >= SETTLE_MAX_S) break;
            status(rep, leg, "settling", settleTimer.seconds());
        }
        if (aborted || !opModeIsActive()) return;

        recordLeg(rep, leg, arrival, follower.pose(), end, maxCross, legTime, settleTimer.seconds(), settled, false);
        pause(rep, leg, end);
    }

    private void pause(int rep, String leg, Pose end) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && !checkAbort() && t.seconds() < PAUSE_S) {
            loopOnce(rep, leg, end);
            status(rep, leg, "pause", t.seconds());
        }
    }

    private void loopOnce(int rep, String leg, Pose end) {
        LiveForesight.apply(follower);
        follower.update();
        double v = log.readVoltage();
        Pose p = follower.pose();
        Twist tw = follower.twist();
        Pose target = follower.following() && follower.closestPose() != null ? follower.closestPose() : end;
        double crossTrack = follower.following() ? foresight.translationalError() : p.distance(end);
        double headingErrDeg = Math.toDegrees(Angle.normalizeSigned(target.heading() - p.heading()));
        double speed = Math.hypot(tw.vx, tw.vy);

        log.loopRow(runTime.seconds(), testIndex + 1, rep + leg, follower.mode(), p.x(), p.y(), Math.toDegrees(p.heading()),
                target.x(), target.y(), Math.toDegrees(target.heading()), crossTrack, headingErrDeg,
                speed, Math.toDegrees(tw.omega), foresight.targetVelocity(), foresight.isBraking() ? 1 : 0, v);

        TelemetryPacket pk = log.packet();
        pk.put("cross_track_in", crossTrack);
        pk.put("heading_err_deg", headingErrDeg);
        pk.put("speed", speed);
        pk.put("target_velocity", foresight.targetVelocity());
        pk.put("end_error_in", p.distance(end));
        pk.put("voltage", v);
        log.send(pk, p, target, end, fieldOffset);
    }

    private boolean checkAbort() {
        prev.copy(cur);
        cur.copy(gamepad1);
        if (cur.b && !prev.b) {
            aborted = true;
            follower.stop();
            follower.update();
        }
        return aborted;
    }

    // ==================== results ====================

    private void recordLeg(int rep, String leg, Pose arrival, Pose settledPose, Pose end, double maxCross,
                           double legTime, double settleTime, boolean settled, boolean timeout) {
        double sDist = settledPose.distance(end);
        double sDeg = Math.toDegrees(Angle.normalizeSigned(end.heading() - settledPose.heading()));
        double aDist = arrival == null ? Double.NaN : arrival.distance(end);
        double aDeg = arrival == null ? Double.NaN : Math.toDegrees(Angle.normalizeSigned(end.heading() - arrival.heading()));
        boolean pass = !timeout && sDist <= PASS_IN && Math.abs(sDeg) <= PASS_DEG;

        legs++;
        if (pass) passes++;
        settledDist.add(sDist);
        settledDeg.add(Math.abs(sDeg));
        worstCross = Math.max(worstCross, maxCross);
        if (!Double.isNaN(legTime)) totalLegTime += legTime;

        log.resultRow(test, rep, leg, aDist, aDeg, sDist, sDeg, maxCross, legTime, settleTime,
                timeout ? "TIMEOUT" : settled ? "yes" : "no", log.voltage(), LiveForesight.source(), pass ? "PASS" : "FAIL");
        lastLeg = String.format(Locale.US, "%d %s: %s  settled %.2f in / %.2f deg, arrival %.2f in, cross %.2f in, %.2f s",
                rep, leg, pass ? "PASS" : "FAIL", sDist, sDeg, aDist, maxCross, legTime)
                + (timeout ? "  TIMEOUT" : settled ? "" : "  (not settled)");
    }

    private void status(int rep, String leg, String phase, double t) {
        telemetry.addData("Test", test);
        telemetry.addData("Leg", "%d / %d %s - %s %.1f s   (B = abort)", rep, REPEATS, leg, phase, t);
        telemetry.addData("Config", LiveForesight.source());
        Pose p = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Last leg", lastLeg);
        telemetry.addData("So far", "%d / %d legs PASS", passes, legs);
        telemetry.addData("Battery", "%.2f V", log.voltage());
        telemetry.update();
    }

    private void showSummary() {
        telemetry.addData("Test", test);
        telemetry.addData("Config", LiveForesight.source());
        telemetry.addData("PASS", "%d / %d legs   (limit %.2f in, %.1f deg)", passes, legs, PASS_IN, PASS_DEG);
        telemetry.addData("Settled error", "median %.2f in / %.2f deg,  worst %.2f in / %.2f deg",
                median(settledDist), median(settledDeg), max(settledDist), max(settledDeg));
        telemetry.addData("Worst cross-track", "%.2f in", worstCross);
        telemetry.addData("Mean leg time", "%.2f s", legs > 0 ? totalLegTime / legs : Double.NaN);
        telemetry.addData("Last leg", lastLeg);
        telemetry.addData("Battery", "%.2f V", log.voltage());
        telemetry.addData("Log", log.fileStatus());
    }

    private void writeSummary() {
        log.resultRow(test, "SUMMARY", passes + "/" + legs, "", "", median(settledDist), median(settledDeg), worstCross,
                legs > 0 ? totalLegTime / legs : Double.NaN, "", "worst " + String.format(Locale.US, "%.2f in / %.2f deg",
                        max(settledDist), max(settledDeg)), log.voltage(), LiveForesight.source(),
                legs > 0 && passes == legs ? "PASS" : "FAIL");
    }

    private static double median(List<Double> values) {
        if (values.isEmpty()) return Double.NaN;
        List<Double> s = new ArrayList<>(values);
        Collections.sort(s);
        int n = s.size();
        return n % 2 == 1 ? s.get(n / 2) : (s.get(n / 2 - 1) + s.get(n / 2)) / 2;
    }

    private static double max(List<Double> values) {
        double m = Double.NaN;
        for (double v : values) if (Double.isNaN(m) || v > m) m = v;
        return m;
    }

    // ==================== test paths: {out, back} ====================

    private Path[] buildPaths(int index) {
        double d = DISTANCE;
        Pose o = new Pose(0, 0, 0);
        fieldOffset = 0;
        switch (index) {
            case 0: {
                Pose e = new Pose(d, 0, 0);
                return new Path[]{Paths.line(o, e).constant(0), Paths.line(e, o).constant(0)};
            }
            case 1: {
                Pose e = new Pose(0, d, 0);
                return new Path[]{Paths.line(o, e).constant(0), Paths.line(e, o).constant(0)};
            }
            case 2: {
                Pose e = new Pose(d * 0.75, d * 0.75, 0);
                return new Path[]{Paths.line(o, e).constant(0), Paths.line(e, o).constant(0)};
            }
            case 3: {
                Pose e = new Pose(d, 0, Math.toRadians(90));
                return new Path[]{Paths.line(o, e).linear(o, e), Paths.line(e, o).linear(e, o)};
            }
            case 4: {
                Pose c = new Pose(d, 0, 0), e = new Pose(d, d * 0.75, 0);
                return new Path[]{Paths.curve(o, c, e).constant(0), Paths.curve(e, c, o).constant(0)};
            }
            case 5: {
                fieldOffset = 70.75;
                Pose s = sankalp_red_up_2_tip_park.START, g = sankalp_red_up_2_tip_park.GARDEN;
                return new Path[]{sankalp_red_up_2_tip_park.preloadToGarden(),
                        Paths.curve(g, sankalp_red_up_2_tip_park.GARDEN_CONTROL, s).linear(g, s)};
            }
            default: {
                fieldOffset = 70.75;
                // out: the real auto path. back: same curve reversed, turn back to 270 in the first 30 %.
                Pose g = sankalp_red_up_2_tip_park.GARDEN, sh = sankalp_red_up_2_tip_park.SHOOT;
                Path back = Paths.curve(sh, sankalp_red_up_2_tip_park.SHOOT_CONTROL, g).heading(Interpolator.piecewise()
                        .until(0.3, Interpolator.linear(sh.heading(), g.heading()))
                        .until(1, Interpolator.constant(g.heading())));
                return new Path[]{sankalp_red_up_2_tip_park.gardenToShoot(), back};
            }
        }
    }
}
