package org.firstinspires.ftc.teamcode.validation;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystems.HiveCamSubsystem;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

/*
 * HIVE CAM TEST - mount / measure the turret webcam for the half tip CAM autos. No driving.
 *
 * Put the robot on the half tip start pose, press INIT (camera stream: Driver Hub 3-dot menu -> Camera Stream).
 * Gamepad 1:
 *   X / B          watch the RED DOWN CELL (30-33) / BLUE DOWN CELL (38-41)
 *   Y              turret to the shoot aim of that alliance (RED_UP_TURRET_SHOOT2 / BLUE_UP_TURRET_SHOOT2)
 *   Dpad L / R     turret - / + 0.01        Dpad down / up   turret - / + 0.001
 *   LB / LT        exposure + / - 1 ms      RB / RT          gain + / - 5
 *   A              manual <-> auto exposure
 *   EXPOSURE: point at the CELL, lower the exposure until detection gets unreliable, go 1-2 ms up,
 *   raise the gain if too dark. Copy CAM_EXPOSURE_MS / CAM_GAIN / CAM_EXPOSURE_MANUAL into GlobalsAuto.
 *
 * The SDK reports a CELL's 4 tags as ONE cluster ("RED SCORING" = 30-33, "BLUE AUDIENCE" = 38-41 ...).
 * Telemetry: every cluster / tag seen with its camera-relative pose and its height above the tiles
 *   (from CAM_HEIGHT_IN + CAM_PITCH_DEG), and the TIPPED result for the watched CELL.
 * HOW TO SET THE NUMBERS (GlobalsAuto, Dashboard):
 *   1. CAM_HEIGHT_IN = measured lens height above the tiles.
 *   2. A LOWERED CELL in view: each tag shows a "pitch fit" = the CAM_PITCH_DEG that would put that tag at
 *      LOWERED_TAG_HEIGHT_IN (27 in; tape-measure the real tag centre height and change it below if different).
 *      Put that pitch into GlobalsAuto CAM_PITCH_DEG, then the lowered tags should read ~27 in.
 *   3. Tip the HIVE by hand: raised-CELL tag heights should be clearly higher -> CAM_TIP_HEIGHT_IN between the two.
 */
@TeleOp(name = "Hive Cam Test", group = "Validation")
public class HiveCamTest extends LinearOpMode {

    private static final double LOWERED_TAG_HEIGHT_IN = 27.0;   // rough lowered-CELL tag centre height, for the pitch fit

    @Override
    public void runOpMode() {
        CommandScheduler.getInstance().reset();
        RobotHardware robot = RobotHardware.getInstance();
        robot.init(hardwareMap);

        boolean red = true;
        HiveCamSubsystem cam = new HiveCamSubsystem(hardwareMap, HiveCamSubsystem.RED_DOWN_TAGS);

        double turret = RED_UP_TURRET_SHOOT2;
        robot.setTurret(turret);

        Gamepad cur = new Gamepad(), prev = new Gamepad();

        while (opModeInInit() || opModeIsActive()) {
            robot.clearBulkCache();
            CommandScheduler.getInstance().run();   // cam.periodic()
            prev.copy(cur);
            cur.copy(gamepad1);

            if (cur.x && !prev.x) red = true;
            if (cur.b && !prev.b) red = false;
            cam.setTarget(red ? HiveCamSubsystem.RED_DOWN_TAGS : HiveCamSubsystem.BLUE_DOWN_TAGS);
            boolean lt = cur.left_trigger > 0.5, plt = prev.left_trigger > 0.5;
            boolean rt = cur.right_trigger > 0.5, prt = prev.right_trigger > 0.5;
            if (cur.left_bumper && !prev.left_bumper) CAM_EXPOSURE_MS++;
            if (lt && !plt) CAM_EXPOSURE_MS--;
            if (cur.right_bumper && !prev.right_bumper) CAM_GAIN += 5;
            if (rt && !prt) CAM_GAIN -= 5;
            if (cur.a && !prev.a) CAM_EXPOSURE_MANUAL = !CAM_EXPOSURE_MANUAL;
            CAM_EXPOSURE_MS = Range.clip(CAM_EXPOSURE_MS, cam.minExposure, cam.maxExposure);
            CAM_GAIN = Range.clip(CAM_GAIN, cam.minGain, cam.maxGain);
            double t = turret;
            if (cur.y && !prev.y) t = red ? RED_UP_TURRET_SHOOT2 : BLUE_UP_TURRET_SHOOT2;
            if (cur.dpad_left && !prev.dpad_left) t -= 0.01;
            if (cur.dpad_right && !prev.dpad_right) t += 0.01;
            if (cur.dpad_down && !prev.dpad_down) t -= 0.001;
            if (cur.dpad_up && !prev.dpad_up) t += 0.001;
            t = Range.clip(t, 0, 1);
            if (t != turret) {
                turret = t;
                robot.setTurret(turret);
            }

            telemetry.addLine("HIVE CAM TEST  GP1: X red / B blue, Y turret aim, dpad turret, LB/LT exp, RB/RT gain, A auto/manual");
            telemetry.addData("Watching", red ? "RED DOWN CELL 30-33 (RED SCORING)" : "BLUE DOWN CELL 38-41 (BLUE AUDIENCE)");
            telemetry.addData("Turret", "%.3f", turret);
            telemetry.addData("Camera", "%s | height %.1f in, pitch %.1f deg, tip >= %.1f in, lens %s, %s",
                    cam.isStreaming() ? "STREAMING" : "starting...",
                    CAM_HEIGHT_IN, CAM_PITCH_DEG, CAM_TIP_HEIGHT_IN, CAM_FX > 0 ? "set" : "SDK estimate",
                    CAM_UPSIDE_DOWN ? "UPSIDE DOWN" : "upright");
            if (CAM_EXPOSURE_MANUAL) {
                telemetry.addData("Exposure (LB/LT)", "%d ms  (%d - %d)", CAM_EXPOSURE_MS, cam.minExposure, cam.maxExposure);
                telemetry.addData("Gain (RB/RT)", "%d  (%d - %d)", CAM_GAIN, cam.minGain, cam.maxGain);
            } else {
                telemetry.addData("Exposure (A)", "AUTO");
            }
            telemetry.addData("Decimation", CAM_DECIMATION);
            telemetry.addData("RESULT", cam.statusText());

            telemetry.addData("Seen", cam.lastDetections.size());
            for (AprilTagDetection d : cam.lastDetections) {
                String label = HiveCamSubsystem.labelOf(d);
                if (d.ftcPose == null) {
                    telemetry.addData(label, "no pose");
                    continue;
                }
                boolean target = cam.isTarget(d);
                telemetry.addData(label + (target ? " *" : ""),
                        "height %.1f in | fwd %.1f up %.1f right %.1f | range %.1f elev %.1f deg",
                        HiveCamSubsystem.heightOf(d), HiveCamSubsystem.fwdOf(d), HiveCamSubsystem.upOf(d),
                        HiveCamSubsystem.rightOf(d), d.ftcPose.range, HiveCamSubsystem.elevationOf(d));
                // pitch that would put this at LOWERED_TAG_HEIGHT_IN (use only with a LOWERED CELL in view)
                double r = Math.hypot(HiveCamSubsystem.fwdOf(d), HiveCamSubsystem.upOf(d));
                double sn = (LOWERED_TAG_HEIGHT_IN - CAM_HEIGHT_IN) / r;
                if (r > 0 && Math.abs(sn) <= 1) {
                    double fit = Math.toDegrees(Math.asin(sn) - Math.atan2(HiveCamSubsystem.upOf(d), HiveCamSubsystem.fwdOf(d)));
                    telemetry.addData(String.format(java.util.Locale.US, "   pitch fit (if LOWERED, %.0f in)", LOWERED_TAG_HEIGHT_IN), "%.1f deg", fit);
                }
            }
            telemetry.update();
        }

        cam.close();
        CommandScheduler.getInstance().reset();
    }
}
