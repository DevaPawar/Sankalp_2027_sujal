package org.firstinspires.ftc.teamcode.validation;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTurret.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTurret;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.SafePose;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem5;
import org.firstinspires.ftc.teamcode.sujal.RobotLogger;

import java.util.Locale;

/*
 * TURRET CALIBRATION (for TeleOp 5). Moves ONLY the turret servos. Wheels are not driven (push the robot by hand).
 * Every value you save is also written to the log: /sdcard/FIRST/robotlogs/turret_cal_<date_time>.csv
 * Saved values live in GlobalsTurret on the robot until the app restarts -> TYPE THEM INTO GlobalsTurret.java.
 *
 * INIT: RB = RED, LB = BLUE (for the aim check). Press START - the turret moves only after START.
 *
 * MODE 1 - SERVO (start mode)
 *   Dpad left / right   servo -/+ 0.02        Dpad down / up   servo -/+ 0.005 (fine)
 *   X   save as T5_SERVO_LEFT_90   (turret points exactly at the robot's LEFT side)
 *   Y   save as T5_SERVO_BACK      (turret points exactly BACKWARDS)
 *   B   save as T5_SERVO_RIGHT_90  (turret points exactly at the robot's RIGHT side)
 *   LB  save as T5_SERVO_MIN       RB  save as T5_SERVO_MAX   (the safe ends: no wire pull, no hit, servo not buzzing)
 *   A   test: go to 90 -> 180 -> 270 -> 90 deg with the saved map (check each one with a square / tape line)
 *
 * MODE 2 - AIM CHECK (left stick click switches modes)
 *   Put the robot on the alliance START pose (GlobalsTeleOp RED_/BLUE_START). The turret tracks the nearest hive.
 *   Look along the shooter: it must point at the hive. Push the robot by hand to other places/headings: it should
 *   keep pointing at the hive (odometry runs, wheels free).
 *   Dpad left / right  aim trim T5_TRIM_DEG +/- 0.5 deg (only if EVERY place is off the same way)
 *   Dpad up            goal AUTO -> FORCE_UP -> FORCE_DOWN
 *   B                  pose reset to the alliance START pose
 */
@TeleOp(name = "Turret Calibration (TeleOp 5)", group = "Validation")
public class TurretCalibration extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotHardware robot = RobotHardware.getInstance();
        robot.init(hardwareMap);
        TurretSubsystem5 turret = new TurretSubsystem5(robot);
        Follower follower = Constants.create(hardwareMap);

        RobotLogger log = new RobotLogger("turret_cal",
                RobotLogger.text("mode", true),
                RobotLogger.num("servo", 3),
                RobotLogger.num("deg", 1),
                RobotLogger.num("x", 1), RobotLogger.num("y", 1), RobotLogger.num("h_deg", 1),
                RobotLogger.num("dist", 1),
                RobotLogger.num("cmd_deg", 1),
                RobotLogger.flag("at_limit", true));
        log.settings(GlobalsTurret.class);

        Gamepad cur = new Gamepad(), prev = new Gamepad();
        double servo = T5_SERVO_BACK;
        boolean aimMode = false;
        int testStep = -1;
        String note = "";

        while (opModeInInit()) {
            if (gamepad1.right_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.RED);
            if (gamepad1.left_bumper) RobotHardware.setAlliance(RobotHardware.Alliance.BLUE);
            telemetry.addLine("Turret Calibration - press START (the turret moves after START)");
            telemetry.addData("Alliance (RB red / LB blue)", RobotHardware.getAlliance());
            telemetry.addData("Log", log.status());
            telemetry.update();
        }
        if (isStopRequested()) { log.close(); return; }

        SafePose.set(hardwareMap, follower, startPose());
        follower.update();
        turret.poseWasReset();
        log.start();
        turret.setServo(servo);

        while (opModeIsActive()) {
            robot.clearBulkCache();
            prev.copy(cur);
            cur.copy(gamepad1);
            follower.update();
            Pose p = follower.pose();

            if (cur.left_stick_button && !prev.left_stick_button) {
                aimMode = !aimMode;
                if (aimMode) {
                    turret.setTracking(true);
                    note = "AIM CHECK: robot on the START pose, turret must point at the hive";
                } else {
                    servo = Double.isNaN(turret.servoPos) ? T5_SERVO_BACK : turret.servoPos;
                    turret.setServo(servo);
                    note = "SERVO mode";
                }
                log.event(note);
            }

            if (!aimMode) {
                double step = 0;
                if (cur.dpad_right && !prev.dpad_right) step = 0.02;
                if (cur.dpad_left && !prev.dpad_left) step = -0.02;
                if (cur.dpad_up && !prev.dpad_up) step = 0.005;
                if (cur.dpad_down && !prev.dpad_down) step = -0.005;
                if (step != 0) {
                    servo = Range.clip(servo + step, 0, 1);
                    turret.setServo(servo);
                    testStep = -1;
                }
                if (cur.x && !prev.x) { T5_SERVO_LEFT_90 = servo; note = save("T5_SERVO_LEFT_90", servo, log); }
                if (cur.y && !prev.y) { T5_SERVO_BACK = servo; note = save("T5_SERVO_BACK", servo, log); }
                if (cur.b && !prev.b) { T5_SERVO_RIGHT_90 = servo; note = save("T5_SERVO_RIGHT_90", servo, log); }
                if (cur.left_bumper && !prev.left_bumper) { T5_SERVO_MIN = servo; note = save("T5_SERVO_MIN", servo, log); }
                if (cur.right_bumper && !prev.right_bumper) { T5_SERVO_MAX = servo; note = save("T5_SERVO_MAX", servo, log); }
                if (cur.a && !prev.a) {
                    double[] test = {90, 180, 270};
                    testStep = (testStep + 1) % test.length;
                    servo = TurretSubsystem5.degToPos(TurretSubsystem5.clampDeg(test[testStep]));
                    turret.setServo(servo);
                    note = String.format(Locale.US, "TEST %.0f deg -> servo %.3f : check it with a square", test[testStep], servo);
                    log.event(note);
                }
            } else {
                if (cur.dpad_right && !prev.dpad_right) { T5_TRIM_DEG -= 0.5; note = save("T5_TRIM_DEG", T5_TRIM_DEG, log); }
                if (cur.dpad_left && !prev.dpad_left) { T5_TRIM_DEG += 0.5; note = save("T5_TRIM_DEG", T5_TRIM_DEG, log); }
                if (cur.dpad_up && !prev.dpad_up) { turret.cycleGoalMode(); turret.forceRewrite(); }
                if (cur.b && !prev.b) {
                    SafePose.set(hardwareMap, follower, startPose());
                    follower.update();
                    turret.poseWasReset();
                    p = follower.pose();
                    note = "pose reset: alliance START pose";
                    log.event(note);
                }
                turret.update(p);
            }

            log.row();
            log.add(aimMode ? "AIM" : "SERVO");
            log.add(turret.servoPos);
            log.add(TurretSubsystem5.posToDeg(turret.servoPos));
            log.add(p.x()); log.add(p.y()); log.add(Math.toDegrees(p.heading()));
            log.add(turret.distance);
            log.add(turret.commandedDeg);
            log.add(turret.atLimit);
            log.commit();

            telemetry.addLine(aimMode ? "MODE 2: AIM CHECK (left stick click = servo mode)"
                                      : "MODE 1: SERVO (left stick click = aim check)");
            telemetry.addData("Servo", "%.3f  = %.1f deg with the saved map", turret.servoPos, TurretSubsystem5.posToDeg(turret.servoPos));
            telemetry.addData("Saved LEFT_90 / BACK / RIGHT_90", "%.3f / %.3f / %.3f", T5_SERVO_LEFT_90, T5_SERVO_BACK, T5_SERVO_RIGHT_90);
            telemetry.addData("Saved MIN / MAX", "%.3f / %.3f  -> reach %.0f .. %.0f deg", T5_SERVO_MIN, T5_SERVO_MAX,
                    TurretSubsystem5.leftLimitDeg(), TurretSubsystem5.rightLimitDeg());
            if (aimMode) {
                telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
                telemetry.addData("Goal / hive", "%s %s (%.1f, %.1f)  distance %.1f in", RobotHardware.getAlliance(),
                        turret.activeHive, turret.goalX, turret.goalY, turret.distance);
                telemetry.addData("Aim deg", "%.1f%s   trim %+.1f", turret.commandedDeg, turret.atLimit ? "  AT LIMIT" : "", T5_TRIM_DEG);
                telemetry.addLine("Dpad L/R trim | Dpad up goal mode | B pose reset");
            } else {
                telemetry.addLine("Dpad L/R +-0.02, D/U +-0.005 | X LEFT_90, Y BACK, B RIGHT_90, LB MIN, RB MAX | A test 90/180/270");
            }
            if (!note.isEmpty()) telemetry.addLine(note);
            telemetry.addLine("Type the saved values into GlobalsTurret.java (lost on app restart)!");
            telemetry.addData("Log", log.status());
            telemetry.update();
        }
        log.event("STOP");
        log.comment(String.format(Locale.US, "FINAL T5_SERVO_LEFT_90=%.3f T5_SERVO_BACK=%.3f T5_SERVO_RIGHT_90=%.3f T5_SERVO_MIN=%.3f T5_SERVO_MAX=%.3f T5_TRIM_DEG=%.1f",
                T5_SERVO_LEFT_90, T5_SERVO_BACK, T5_SERVO_RIGHT_90, T5_SERVO_MIN, T5_SERVO_MAX, T5_TRIM_DEG));
        log.close();
    }

    private static String save(String name, double value, RobotLogger log) {
        String s = String.format(Locale.US, "SAVED %s = %.3f", name, value);
        log.event(s);
        return s;
    }

    private static Pose startPose() {
        return RobotHardware.isRed()
                ? new Pose(GlobalsTeleOp.RED_START_X, GlobalsTeleOp.RED_START_Y, Math.toRadians(GlobalsTeleOp.RED_START_H))
                : new Pose(GlobalsTeleOp.BLUE_START_X, GlobalsTeleOp.BLUE_START_Y, Math.toRadians(GlobalsTeleOp.BLUE_START_H));
    }
}
