package org.firstinspires.ftc.teamcode.validation;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.vision.TipDetector;

/*
 * TIP CAM TUNE (sujal, 2026-12-29) - set up the hive tip camera (vision/TipDetector, GlobalsAuto TIP_CAM_*).
 * Nothing drives. The turret goes to RED_DOWN_V2_TURRET_PRELOAD (where the CAM auto looks) after START.
 *
 *   gamepad1 dpad UP / DOWN    exposure +1 / -1 ms      (manual exposure)
 *   gamepad1 dpad RIGHT / LEFT gain +5 / -5
 *   gamepad1 X                 manual <-> auto exposure
 *   gamepad1 Y                 red <-> blue cell (tags 30-33 / 38-41)
 *   gamepad1 A                 RELEARN the baseline (cell LOWERED) - like INIT of the auto
 *   gamepad1 B                 ARM = start watching for the tip, like START of the auto
 * Picture: Driver Station 3-dot menu -> Camera Stream (INIT only), or the HDMI / scrcpy live view.
 * When done: WRITE the numbers into GlobalsAuto (exposure, gain, ...), Dashboard / gamepad changes are lost.
 */
@TeleOp(name = "Tip Cam Tune", group = "Test")
public class TipCamTune extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotHardware robot = RobotHardware.getInstance();
        robot.init(hardwareMap);
        int firstTag = TIP_CAM_RED_FIRST_TAG;
        TipDetector tip = new TipDetector(hardwareMap, firstTag, true);

        boolean up = false, down = false, left = false, right = false, a = false, b = false, x = false, y = false;
        boolean turretSet = false;

        while (!isStopRequested()) {
            robot.clearBulkCache();
            tip.update();
            if (opModeIsActive() && !turretSet) {          // servos may only move after START
                robot.setTurret(RED_DOWN_V2_TURRET_PRELOAD);
                turretSet = true;
            }

            if (gamepad1.dpad_up && !up) TIP_CAM_EXPOSURE_MS++;
            if (gamepad1.dpad_down && !down) TIP_CAM_EXPOSURE_MS = Math.max(0, TIP_CAM_EXPOSURE_MS - 1);
            if (gamepad1.dpad_right && !right) TIP_CAM_GAIN += 5;
            if (gamepad1.dpad_left && !left) TIP_CAM_GAIN = Math.max(0, TIP_CAM_GAIN - 5);
            if (gamepad1.x && !x) TIP_CAM_MANUAL_EXPOSURE = !TIP_CAM_MANUAL_EXPOSURE;
            if (gamepad1.a && !a) tip.relearn();
            if (gamepad1.b && !b) tip.arm();
            if (gamepad1.y && !y) {                        // other alliance cell: new detector
                firstTag = firstTag == TIP_CAM_RED_FIRST_TAG ? TIP_CAM_BLUE_FIRST_TAG : TIP_CAM_RED_FIRST_TAG;
                tip.close();
                sleep(500);
                tip = new TipDetector(hardwareMap, firstTag, true);
            }
            up = gamepad1.dpad_up; down = gamepad1.dpad_down; left = gamepad1.dpad_left; right = gamepad1.dpad_right;
            a = gamepad1.a; b = gamepad1.b; x = gamepad1.x; y = gamepad1.y;

            telemetry.addLine("TIP CAM TUNE - cell tags " + firstTag + "-" + (firstTag + 3) + "   (Y = other alliance)");
            telemetry.addData("State", "%s   fps %.0f   frames %d", tip.state(), tip.fps(), tip.frames());
            if (tip.error() != null) telemetry.addData("ERROR", tip.error());
            telemetry.addData("Camera", tip.controlsText());
            telemetry.addData("Target tags seen", "%s   (others: %s)", tip.seenText(), tip.otherTags().isEmpty() ? "-" : tip.otherTags());
            telemetry.addData("Worst margin / range", "%.0f / %.1f in   (margin should stay > 40)", tip.margin(), tip.range());
            telemetry.addData("Height vs lens / above tiles", "%.1f / %.1f in", tip.height(), tip.absHeight());
            telemetry.addData("Baseline (A = relearn)", tip.baselineText());
            telemetry.addData("RISE", "%.1f in   (TIPPED at >= %.1f)", tip.rise(), TIP_CAM_RISE_IN);
            telemetry.addData("Watching (B = arm)", "%s   high frames %d / %d   tipped: %b",
                    tip.state(), tip.tipFrames(), TIP_CAM_CONFIRM_FRAMES, tip.isTipped());
            if (tip.isTipped()) telemetry.addData("Tipped by", tip.tippedBy());
            telemetry.addLine("dpad up/down exposure, left/right gain, X manual/auto | WRITE the values into GlobalsAuto");
            telemetry.update();
        }
        tip.close();
    }
}
