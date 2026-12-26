package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.imu.NavxIMU;

/*
 * Pedro Pathing 3.0 constants.
 *
 * Drivetrain - Mecanum (fl, fr, bl, br)
 * Localizer  - Two Wheel (forward + strafe dead wheel) with navX heading
 * Algorithm  - Foresight
 *
 * Tuning order (Tuning OpMode on the Driver Hub / Panels):
 *   1. Mecanum Tuner    -> paste into drivetrainConfig
 *   2. Two Wheel Tuner  -> paste into localizerConfig (IMU Type = NAVX, keep c.imu.set(new NavxIMU()))
 *      Validation OpModes (Pod Port Checkf, Ticks Per Inch, Pod Offset) can double check step 2
 *   3. Foresight Tuner  -> replace the whole foresightConfig block
 *   4. Tests            -> Localization / Line / Curve / Hold to check
 */
public class Constants {

    // Follower takes (localizer, drivetrain, algorithm) in Pedro 3.0.2
    public static Follower create(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), algorithm());
    }

    public static Drivetrain drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap h) {
        return new TwoWheelLocalizer(h, localizerConfig);
    }

    public static Foresight algorithm() {
        return new Foresight(foresightConfig);
    }

    //TODO Drivetrain - Mecanum Tuner
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {

                c.frontLeftName.set("fl");
                c.frontRightName.set("fr");
                c.backLeftName.set("bl");
                c.backRightName.set("br");
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

                c.manualBrakeMode.set(true);
            }
    );

    //TODO Localizer - Two Wheel + navX
    // Dead wheels are read through the encoder port of a motor, so the pod names are the
    // motor names whose encoder port each pod is plugged into. Change these to match the wiring.
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("br");//"br"
        c.yPodName.set("fr");//"fr"
        c.imuName.set("navx");
        c.xPodOffset.set(3.6765130690951917);
        c.yPodOffset.set(0.875442216289385);
        c.forwardTicksToInches.set(7.162262789951185E-4);
        c.strafeTicksToInches.set(7.162978647268316E-4);
        c.xPodDirection.set(Encoder.REVERSE);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new NavxIMU());
    });


    //SANKALP
//    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
//        c.xPodName.set("fl");//"br"
//        c.yPodName.set("bl");//"fr"
//        c.imuName.set("navx");
//        c.xPodOffset.set(-1.6827399686);   // Pod Offset Validation 2026-12-04: avg of 3 trials x 5 turns (-1.70/-1.50/-1.84, corr +0.39), wander 1.8-3.3 in, ruler ~1.5 in, was -2.0695945076
//        c.yPodOffset.set(-6.3529800875);   // Pod Offset Validation 2026-12-04: avg of 3 trials x 5 turns (-6.41/-6.35/-6.30, corr -0.34), ruler -6 behind, was -6.0112709567
//        c.forwardTicksToInches.set(7.2192359155E-4);   // Ticks Per Inch Validation 2026-12-01: avg of 5 x 48 in, spread 0.18 % (was 7.266097973807163E-4)
//        c.strafeTicksToInches.set(7.2716873243E-4);    // Ticks Per Inch Validation 2026-12-01: avg of 5 x 48 in, spread 0.17 % (was 7.348061601771524E-4)
//        c.xPodDirection.set(Encoder.REVERSE);
//        c.yPodDirection.set(Encoder.FORWARD);
//        c.imu.set(new NavxIMU());
//    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.24236485197391602);
                Controller secondaryTranslationalForward = Controller.proportional(0.08954733669624504);
                Controller primaryTranslationalLateral = Controller.proportional(0.3482880729822492);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12868313653823202);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.00934277181344666));
                c.brake.set(Controller.proportionalFeedforward(0.007941356041429662));

                c.headingFeedback.set(Controller.proportional(3.6067659168789215));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07752373646325772, 0.003123497245110186));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08377394062752297, 0.06975942324848489));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.00267630025560486, 0.002200988519145979));

                c.maxAchievableForwardVelocity.set(93.64764514197061);
                c.maxAchievableStrafeVelocity.set(76.56622913336965);
                c.naturalForwardDeceleration.set(24.392671690092325);
                c.naturalStrafeDeceleration.set(54.9032442409665);
            }
    );

    public static ForesightConfig foresightConfig1 = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3263316382683804);
                Controller secondaryTranslationalForward = Controller.proportional(0.12057082059819825);
                Controller primaryTranslationalLateral = Controller.proportional(0.921945322674138);
                Controller secondaryTranslationalLateral = Controller.proportional(0.34063416189536594);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011222512172644947));
                c.brake.set(Controller.proportionalFeedforward(0.009539135346748205));


                c.headingFeedback.set(Controller.proportional(1.427507960110867));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.010355965845673146, -1.561055102567542E-4));
//                c.headingFeedback.set(Controller.proportional(5.88349040422524));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.005051117857816463, 6.629219991434026E-5));

                c.linearBrakeCoefficients.set(Matrix.diag(0.033390492480999366, 0.03893953187624975));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.004443865887461795, 0.003633382394779894));

                c.maxAchievableForwardVelocity.set(80.11477811768587);
                c.maxAchievableStrafeVelocity.set(53.946552941836174);
                c.naturalForwardDeceleration.set(36.555851753489925);
                c.naturalStrafeDeceleration.set(77.4910038583609);
            }
    );

//    //TODO Foresight - PLACEHOLDER values from the old project, only so the code builds and the
//    // Follower can be created. Replace the whole block with the Foresight Tuner output.
//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.32900309557057456);
//                Controller secondaryTranslationalForward = Controller.proportional(0.12155785268870517);
//                Controller primaryTranslationalLateral = Controller.proportional(0.6829112851919988);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.2523174721528301);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.011394923634594224));
//                c.brake.set(Controller.proportionalFeedforward(0.00968568508940509));
//
//                c.headingFeedback.set(Controller.proportional(1.427507960110867));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.010355965845673146, -1.561055102567542E-4));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.08252196731316461, 0.011944901316690008));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0032473091255937826, 0.004367293399545837));
//
//                c.maxAchievableForwardVelocity.set(81.7570338280813);
//                c.maxAchievableStrafeVelocity.set(61.13027873950481);
//                c.naturalForwardDeceleration.set(33.97919434076063);
//                c.naturalStrafeDeceleration.set(78.83729814028017);
//            }
//    );
}
