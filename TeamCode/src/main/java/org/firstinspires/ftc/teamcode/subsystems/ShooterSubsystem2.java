package org.firstinspires.ftc.teamcode.subsystems;//package org.firstinspires.ftc.teamcode.subsystems;
//
//import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.*;
//
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.util.ElapsedTime;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
//
///*
// * SHOOTER SUBSYSTEM 2 - same as ShooterSubsystem (flap, servo2, hood, commands), but the flywheel
// * runs a simple software controller (2026-12-03: boost + kD removed):
// *     power = [kS + kV*target + kP*(target - velocity)] * (SHOOTER_V2_NOMINAL_VOLTAGE / battery V), 0..1
// *
// * 2026-12-03: shooter1 + shooter2 drive ONE flywheel ->
// *   measured speed  velocity = average of both encoders (v1, v2 are still shown on their own)
// *   ONE controller  (GlobalsTeleOp SHOOTER_V2_*), the SAME power goes to both motors
// * Both motors RUN_WITHOUT_ENCODER (the encoders still read).
// *
// * Also: shot tracking (velocity drop after being at speed = a shot -> lastDrop, lastRecoveryMs,
// * shots) and a kV estimate for tuning.
// * Turret: TURRET_V1_POS (same as TeleOp 1).
// */
//public class ShooterSubsystem2 extends ShooterSubsystem {
//
//    private final RobotHardware robot;
//
//    public final ShotTracker shot = new ShotTracker();
//
//    public double power = 0;                    // the one power sent to both motors
//    public double ksTerm = 0, kvTerm = 0, kpTerm = 0;   // the 3 parts of the power (before voltage comp), telemetry
//    public double voltageScale = 1;             // NOMINAL / battery (1 = no compensation)
//    private double filteredVoltage = Double.NaN;
//
//    public ShooterSubsystem2(RobotHardware robot) {
//        super(robot);
//        this.robot = robot;
//        robot.shooter1.setPower(0);
//        robot.shooter2.setPower(0);
//        robot.shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // in case a hub-PID OpMode ran before
//        robot.shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//    }
//
//    // ==================== STATES ====================
//
//    @Override
//    public void updateState(SHOOTER state) {
//        super.updateState(state);
//    }
//
//    @Override
//    public void updateState(TURRET state) {
//        robot.setTurret(TURRET_V1_POS);
//    }
//
//    /** Ready = ON and the flywheel (average of both encoders) within buffer ticks/s of the target. */
//    @Override
//    public boolean isReadyToShoot(double buffer) {
//        return isOn() && Math.abs(target - velocity) <= buffer;
//    }
//
//    @Override
//    public boolean isReadyToShoot() {
//        return isReadyToShoot(SHOOTER_V2_READY_TOL);
//    }
//
//    // ==================== EVERY LOOP ====================
//
//    @Override
//    public void periodic() {
//        v1 = robot.getShooter1Velocity();
//        v2 = robot.getShooter2Velocity();
//        velocity = (v1 + v2) / 2;   // one flywheel, two encoders
//
//        // battery voltage, low-pass filtered
//        double v = robot.voltageSensor.getVoltage();
//        if (Double.isNaN(filteredVoltage)) filteredVoltage = v;
//        filteredVoltage += Range.clip(SHOOTER_V2_VOLTAGE_FILTER, 0, 1) * (v - filteredVoltage);
//        voltage = filteredVoltage;
//        voltageScale = (SHOOTER_V2_VOLTAGE_COMP && filteredVoltage > 6.0) ? SHOOTER_V2_NOMINAL_VOLTAGE / filteredVoltage : 1.0;
//
//        boolean on = shooter == SHOOTER.ON;
//        target = on ? Math.max(0, SHOOTER_V2_VELOCITY) : 0;
//
//        if (on) {
//            ksTerm = SHOOTER_V2_kS;
//            kvTerm = SHOOTER_V2_kV * target;
//            kpTerm = SHOOTER_V2_kP * (target - velocity);
//            power = Range.clip((ksTerm + kvTerm + kpTerm) * voltageScale, 0, 1);   // never spin backwards
//        } else {
//            ksTerm = kvTerm = kpTerm = 0;
//            power = 0;
//        }
//        power1 = power;
//        power2 = power;
//        robot.shooter1.setPower(power);   // the SAME power to both motors
//        robot.shooter2.setPower(power);
//
//        shot.update(target, velocity);
//    }
//
//    // ==================== TUNING HELPERS ====================
//
//    /** kV that would hold the current speed with zero error, or NaN when not at speed. */
//    public double kvEstimate() {
//        if (target <= 0 || velocity < 200 || Math.abs(target - velocity) >= SHOOTER_V2_READY_TOL || voltageScale <= 0) {
//            return Double.NaN;
//        }
//        return (power / voltageScale - SHOOTER_V2_kS) / velocity;
//    }
//
//    /** Velocity drop after being at speed = a shot; times how long it takes to get back to speed. */
//    public static class ShotTracker {
//        public double lastDrop = 0, lastRecoveryMs = 0;
//        public int shots = 0;
//        private boolean wasReady = false, inDrop = false;
//        private double dropMinVel = 0;
//        private final ElapsedTime dropTimer = new ElapsedTime();
//
//        void update(double target, double actual) {
//            if (target <= 0) {
//                wasReady = false;
//                inDrop = false;
//                return;
//            }
//            double err = target - actual;
//            if (!inDrop) {
//                // once at speed, stay "armed" until a real drop comes - the speed falls in
//                // 20 t/s steps (1180 -> 1140 -> 1080), so it is not always ready the loop before
//                if (Math.abs(err) < SHOOTER_V2_READY_TOL) wasReady = true;
//                if (wasReady && err > SHOOTER_V2_DROP_DETECT) {
//                    inDrop = true;
//                    dropMinVel = actual;
//                    dropTimer.reset();
//                }
//            } else {
//                dropMinVel = Math.min(dropMinVel, actual);
//                if (Math.abs(err) < SHOOTER_V2_READY_TOL) {
//                    inDrop = false;
//                    wasReady = true;
//                    lastDrop = target - dropMinVel;
//                    lastRecoveryMs = dropTimer.milliseconds();
//                    shots++;
//                }
//            }
//        }
//    }
//}
