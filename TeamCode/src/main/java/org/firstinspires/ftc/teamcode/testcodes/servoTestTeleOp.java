package org.firstinspires.ftc.teamcode.testcodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp

public class servoTestTeleOp extends LinearOpMode {
    Servo servo;

    @Override
    public void runOpMode() throws InterruptedException {
        servo = hardwareMap.get(Servo.class, "servo2");
        waitForStart();
        while (opModeIsActive()) {

            double ServoPose = servo.getPosition();
            if (gamepad1.dpad_up) {
                ServoPose += 0.001;
            }
            if (gamepad1.dpad_down) {
                ServoPose -= 0.001;
            }
            servo.setPosition(ServoPose);
            telemetry.addData("ServoPose", servo.getPosition());
            telemetry.update();
        }
    }
}