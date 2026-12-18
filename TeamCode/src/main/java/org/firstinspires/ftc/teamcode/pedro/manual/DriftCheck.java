package org.firstinspires.ftc.teamcode.pedro.manual;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/*
 * M0  FORESIGHT MANUAL - DRIFT CHECK   (step 0 of docs/Foresight_Manual_Tuner_Plan.md)
 *
 * Is the localizer good enough to tune Foresight with?  PASS = every check within 0.5 in and 1 deg.
 * If it fails: fix pods / offsets / ticks-per-inch / navX first (validation OpModes), NOT Foresight.
 * No motors are driven; the drive motors are set to FLOAT so the robot can be pushed.
 *
 * 1. STILL (starts at START, STILL_S seconds): do not touch the robot. Pose must not move.
 * 2. PUSH checks, as many as you like:
 *      Put a tape mark on the tiles at a wheel / frame corner.  A = zero the pose here.
 *      Push the robot anywhere (a tile square, a long loop, spins) and bring it back EXACTLY onto the mark,
 *      same direction.  X = record this check (error from the mark).
 *      Suggested: 3x a 1-tile square, 3x a long loop (2+ tiles), 3x 5 full turns on the spot.
 *    Y = run the STILL test again.   B = end (summary stays on screen until STOP).
 * Results: telemetry + /sdcard/FIRST/foresight/DriftCheck_*_results.csv
 */
@Config
@TeleOp(name = "M0 Drift Check", group = "Foresight Manual")
public class DriftCheck extends LinearOpMode {

    public static double STILL_S = 20;
    public static double PASS_IN = 0.5, PASS_DEG = 1.0;

    private Localizer localizer;
    private RunLogger log;
    private Pose prevPose = Pose.zero();
    private double pathLength = 0, turned = 0;   // since the last zero (in, deg, heading unwrapped)
    private int checks = 0, passes = 0;
    private double worstDist = 0, worstDeg = 0;

    @Override
    public void runOpMode() {
        for (String name : new String[]{"fl", "fr", "bl", "br"}) {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
        localizer = Constants.localizer(hardwareMap);
        log = new RunLogger(hardwareMap, "DriftCheck",
                "t,phase,x,y,heading_deg,voltage",
                "check,type,error_in,error_x,error_y,error_deg,path_in,turned_deg,still_s,voltage,pass");
        zero();

        while (opModeInInit()) {
            update();
            telemetry.addLine("M0 DRIFT CHECK - motors FLOAT, nothing drives");
            telemetry.addLine("START -> " + (int) STILL_S + " s STILL test (don't touch), then push checks:");
            telemetry.addLine("A zero at mark | push + bring back | X record | Y still test | B end");
            telemetry.addData("Pose", poseText(localizer.pose()));
            telemetry.addData("Battery", "%.2f V", log.readVoltage());
            telemetry.addData("Log", log.fileStatus());
            telemetry.update();
        }
        if (isStopRequested()) {
            log.close();
            return;
        }

        stillTest();

        Gamepad cur = new Gamepad(), prev = new Gamepad();
        boolean ended = false;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive()) {
            update();
            prev.copy(cur);
            cur.copy(gamepad1);
            if (!ended) {
                if (cur.a && !prev.a) zero();
                if (cur.x && !prev.x) record("push", 0);
                if (cur.y && !prev.y) {
                    stillTest();
                    continue;
                }
                if (cur.b && !prev.b) ended = true;
            }
            Pose p = localizer.pose();
            log.loopRow(t.seconds(), "push", p.x(), p.y(), Math.toDegrees(p.heading()), log.voltage());

            telemetry.addLine(ended ? "ENDED - summary below (STOP to exit)"
                    : "PUSH: A zero at mark | push + bring back to mark | X record | Y still test | B end");
            telemetry.addData("Error from mark", "%.2f in (x %.2f, y %.2f), heading %.2f deg",
                    Math.hypot(p.x(), p.y()), p.x(), p.y(), Math.toDegrees(Angle.normalizeSigned(p.heading())));
            telemetry.addData("Since zero", "pushed %.0f in, turned %.0f deg (%.1f turns)", pathLength, turned, turned / 360);
            summary();
            telemetry.update();

            TelemetryPacket pk = log.packet();
            pk.put("error_in", Math.hypot(p.x(), p.y()));
            pk.put("error_deg", Math.toDegrees(Angle.normalizeSigned(p.heading())));
            log.send(pk, p, null, Pose.zero(), 0);
        }
        log.close();
    }

    /** Robot untouched for STILL_S: how far does the pose wander? */
    private void stillTest() {
        zero();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < STILL_S) {
            update();
            Pose p = localizer.pose();
            log.loopRow(t.seconds(), "still", p.x(), p.y(), Math.toDegrees(p.heading()), log.voltage());
            telemetry.addLine("STILL TEST - do NOT touch the robot");
            telemetry.addData("Time", "%.0f / %.0f s", t.seconds(), STILL_S);
            telemetry.addData("Drift", "%.3f in, %.3f deg", Math.hypot(p.x(), p.y()),
                    Math.toDegrees(Angle.normalizeSigned(p.heading())));
            summary();
            telemetry.update();
        }
        if (opModeIsActive()) record("still", STILL_S);
        zero();
    }

    private void record(String type, double stillS) {
        Pose p = localizer.pose();
        double dist = Math.hypot(p.x(), p.y());
        double deg = Math.toDegrees(Angle.normalizeSigned(p.heading()));
        boolean pass = dist <= PASS_IN && Math.abs(deg) <= PASS_DEG;
        checks++;
        if (pass) passes++;
        worstDist = Math.max(worstDist, dist);
        worstDeg = Math.max(worstDeg, Math.abs(deg));
        log.resultRow(checks, type, dist, p.x(), p.y(), deg, pathLength, turned, stillS, log.voltage(), pass ? "PASS" : "FAIL");
        lastResult = String.format(Locale.US, "#%d %s: %.2f in, %.2f deg, after %.0f in / %.0f deg -> %s",
                checks, type, dist, deg, pathLength, turned, pass ? "PASS" : "FAIL");
    }

    private String lastResult = "-";

    private void summary() {
        telemetry.addData("Last check", lastResult);
        telemetry.addData("Checks", "%d, PASS %d, worst %.2f in / %.2f deg  (limit %.1f in / %.1f deg)",
                checks, passes, worstDist, worstDeg, PASS_IN, PASS_DEG);
        telemetry.addData("Battery", "%.2f V", log.voltage());
        telemetry.addData("Log", log.fileStatus());
    }

    private void zero() {
        localizer.setPose(Pose.zero());
        localizer.update();
        prevPose = localizer.pose();
        pathLength = 0;
        turned = 0;
    }

    private void update() {
        localizer.update();
        log.readVoltage();
        Pose p = localizer.pose();
        pathLength += Math.hypot(p.x() - prevPose.x(), p.y() - prevPose.y());
        turned += Math.toDegrees(Angle.normalizeSigned(p.heading() - prevPose.heading()));
        prevPose = p;
    }

    private static String poseText(Pose p) {
        return String.format(Locale.US, "x %.2f  y %.2f  h %.2f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
