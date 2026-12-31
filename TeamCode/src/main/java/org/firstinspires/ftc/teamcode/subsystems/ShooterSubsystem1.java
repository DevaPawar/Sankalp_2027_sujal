package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsTeleOp.*;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/*
 * SHOOTER SUBSYSTEM 1 - same as ShooterSubsystem (flap, servo2, hood, commands, isReadyToShoot),
 * but the flywheel uses the HUB's built-in velocity PIDF:
 *     shooterN.setVelocityPIDFCoefficients(SHOOTER_V1_kP, kI, kD, kF) + shooterN.setVelocity(SHOOTER_V1_VELOCITY)
 *     (2026-12-03: both motors drive ONE flywheel -> the SAME target + PIDF go to both motors,
 *      so the two hub loops can never fight each other)
 *
 * Per motor (GlobalsTeleOp SHOOTER_V1_1_HUB_PID / SHOOTER_V1_2_HUB_PID):
 *   true   HUB PID   RUN_USING_ENCODER, the hub runs the PIDF at 20 Hz+ by itself
 *   false  SOFTWARE  RUN_WITHOUT_ENCODER, our PIDF (SHOOTER1_k* / SHOOTER2_k*) like TeleOp 0
 *
 * SAFETY: the hub PID only works when the motor's encoder counts the same way as the motor turns.
 * If a hub-PID motor reads BACKWARDS (< -SHOOTER_V1_RUNAWAY_TPS) for SHOOTER_V1_RUNAWAY_S while ON,
 * it is switched to SOFTWARE for the rest of the OpMode (runawayN = true, shown on telemetry).
 *
 * Turret: TURRET_V1_POS (TeleOp 1 sends it once).
 *
 * BATTERY COMPENSATION (2026-12-31): OFF unless an OpMode sets battComp = true (only Red Up V5 LOG does).
 * The hub speed control does not know the battery voltage, so the flywheel settles above target on a full battery
 * and below on a low one. With battComp on, the kF sent to the hub is
 *     SHOOTER_V1_kF x battCompRefV / restVoltage   (clipped to +-battCompMax)
 * restVoltage = battery averaged only while the flap is CLOSED (the sag of a shot burst is ignored, so kF is frozen
 * while shooting); kF is only re-sent when it moved > 1 % (one hub command each time).
 * battComp off -> exactly the same as before (SHOOTER_V1_kF sent as it is).
 */
public class ShooterSubsystem1 extends ShooterSubsystem {

    private final RobotHardware robot;

    // what each motor is doing right now
    public boolean hub1 = false, hub2 = false;           // true = hub PID is running that motor
    public boolean runaway1 = false, runaway2 = false;   // safety tripped -> software from now on
    public double raw1 = 0, raw2 = 0;                    // raw getVelocity() (motor direction applied)

    public double target1 = 0, target2 = 0;              // both = SHOOTER_V1_VELOCITY (one flywheel), kept for telemetry

    private boolean modeSet1 = false, modeSet2 = false;
    private double sent1P = Double.NaN, sent1I, sent1D, sent1F;   // last coefficients sent to each hub motor
    private double sent2P = Double.NaN, sent2I, sent2D, sent2F;
    private final ElapsedTime backwards1 = new ElapsedTime(), backwards2 = new ElapsedTime();
    private final SoftPidf soft1 = new SoftPidf(), soft2 = new SoftPidf();
    private final ElapsedTime voltageTimer7 = new ElapsedTime();

    /**
     * Autos: flywheel target for this OpMode only (ticks/s). NaN = use SHOOTER_V1_VELOCITY (TeleOp).
     * The auto never writes SHOOTER_V1_VELOCITY itself, so the next TeleOp keeps its own speed.
     */
    public double velocityOverride = Double.NaN;

    // ---------- battery compensation (see top). OFF by default: only an OpMode that wants it turns it on ----------
    public boolean battComp = false;
    public double battCompRefV = 13.0;               // battery where kF is unchanged
    public double battCompMax = 0.15;                // kF stays within +-15 % of SHOOTER_V1_kF
    public double restVoltage = Double.NaN;          // battery averaged while the flap is CLOSED (log / telemetry)
    public double kFUsed = Double.NaN;               // the kF last sent to the hub (log / telemetry)
    private double compF = Double.NaN, compBase = Double.NaN;
    private static final double REST_FILTER = 0.2;   // per 100 ms reading: ~0.5 s average

    public ShooterSubsystem1(RobotHardware robot) {
        super(robot);
        this.robot = robot;
    }

    public InstantCommand velocityCommand(double ticksPerSecond) {
        return new InstantCommand(() -> velocityOverride = ticksPerSecond);
    }

    // ==================== STATES ====================

    @Override
    public void updateState(SHOOTER state) {
        if (state != shooter) {
            soft1.reset();
            soft2.reset();
            backwards1.reset();
            backwards2.reset();
        }
        super.updateState(state);
    }

    @Override
    public void updateState(TURRET state) {
        robot.setTurret(TURRET_V1_POS);
    }

    // ==================== EVERY LOOP ====================

    @Override
    public void periodic() {
        setupModes();

        raw1 = robot.shooter1.getVelocity();
        raw2 = robot.shooter2.getVelocity();
        v1 = hub1 ? raw1 : robot.getShooter1Velocity();
        v2 = hub2 ? raw2 : robot.getShooter2Velocity();
        velocity = (v1 + v2) / 2;

        if (voltageTimer7.milliseconds() >= 100) {
            voltageTimer7.reset();
            voltage = robot.voltageSensor.getVoltage();
            updateBattComp();
        }

        boolean on = shooter == SHOOTER.ON;
        double wanted = Double.isNaN(velocityOverride) ? SHOOTER_V1_VELOCITY : velocityOverride;
        target1 = on ? wanted : 0;   // one flywheel: the same target for both motors
        target2 = target1;
        target = (target1 + target2) / 2;

        // ---------- safety: a hub-PID motor that reads backwards is running away ----------
        if (on && hub1) {
            if (raw1 > -SHOOTER_V1_RUNAWAY_TPS) backwards1.reset();
            else if (backwards1.seconds() >= SHOOTER_V1_RUNAWAY_S) runaway1 = true;
        }
        if (on && hub2) {
            if (raw2 > -SHOOTER_V1_RUNAWAY_TPS) backwards2.reset();
            else if (backwards2.seconds() >= SHOOTER_V1_RUNAWAY_S) runaway2 = true;
        }
        if (runaway1 || runaway2) setupModes();   // switch the tripped motor right now

        double scale = (SHOOTER_VOLTAGE_COMP && voltage > 1) ? NOMINAL_VOLTAGE / voltage : 1;

        // ---------- shooter1 ----------
        if (hub1) {
            robot.shooter1.setVelocity(target1);  // 0 = stop
            power1 = Double.NaN;                  // the hub decides the power
        } else {
            power1 = on ? Range.clip(soft1.update(target1, v1, SHOOTER1_kP, SHOOTER1_kI, SHOOTER1_kD, SHOOTER1_kF) * scale, 0, 1) : 0;
            robot.shooter1.setPower(power1);
        }

        // ---------- shooter2 ----------
        if (hub2) {
            robot.shooter2.setVelocity(target2);
            power2 = Double.NaN;
        } else {
            power2 = on ? Range.clip(soft2.update(target2, v2, SHOOTER2_kP, SHOOTER2_kI, SHOOTER2_kD, SHOOTER2_kF) * scale, 0, 1) : 0;
            robot.shooter2.setPower(power2);
        }
    }

    /** Battery compensation: new rest voltage (flap CLOSED only) -> new compensated kF (only if it moved > 1 %). */
    private void updateBattComp() {
        if (flap != FLAP.OPEN && voltage > 1) {
            restVoltage = Double.isNaN(restVoltage) ? voltage : restVoltage + REST_FILTER * (voltage - restVoltage);
        }
        double base = SHOOTER_V1_kF;
        double want = base;
        if (!Double.isNaN(restVoltage) && restVoltage > 1 && battCompRefV > 1) {
            double max = Range.clip(battCompMax, 0, 0.5);
            want = base * Range.clip(battCompRefV / restVoltage, 1 - max, 1 + max);
        }
        if (Double.isNaN(compF) || base != compBase || Math.abs(want - compF) > 0.01 * Math.abs(base)) {
            compF = want;
            compBase = base;
        }
    }

    /** The kF to send: SHOOTER_V1_kF as it is, or the battery-compensated one when battComp is on. */
    private double kFNow() {
        return battComp && !Double.isNaN(compF) && compBase == SHOOTER_V1_kF ? compF : SHOOTER_V1_kF;
    }

    /** Puts each motor in the right run mode, and sends the hub PIDF numbers when they change on the Dashboard. */
    private void setupModes() {
        boolean want1 = SHOOTER_V1_1_HUB_PID && !runaway1;
        boolean want2 = SHOOTER_V1_2_HUB_PID && !runaway2;

        if (!modeSet1 || want1 != hub1) {
            setMode(robot.shooter1, want1);
            hub1 = want1;
            modeSet1 = true;
            soft1.reset();
            sent1P = Double.NaN;   // re-send the coefficients
        }
        if (!modeSet2 || want2 != hub2) {
            setMode(robot.shooter2, want2);
            hub2 = want2;
            modeSet2 = true;
            soft2.reset();
            sent2P = Double.NaN;
        }

        // hub coefficients: a hub command each, so only when a number changed (the SAME numbers to both)
        double kF = kFNow();   // = SHOOTER_V1_kF unless battery compensation is on
        if (hub1 && (SHOOTER_V1_kP != sent1P || SHOOTER_V1_kI != sent1I || SHOOTER_V1_kD != sent1D || kF != sent1F)) {
            robot.shooter1.setVelocityPIDFCoefficients(SHOOTER_V1_kP, SHOOTER_V1_kI, SHOOTER_V1_kD, kF);
            sent1P = SHOOTER_V1_kP;
            sent1I = SHOOTER_V1_kI;
            sent1D = SHOOTER_V1_kD;
            sent1F = kF;
            kFUsed = kF;
        }
        if (hub2 && (SHOOTER_V1_kP != sent2P || SHOOTER_V1_kI != sent2I || SHOOTER_V1_kD != sent2D || kF != sent2F)) {
            robot.shooter2.setVelocityPIDFCoefficients(SHOOTER_V1_kP, SHOOTER_V1_kI, SHOOTER_V1_kD, kF);
            sent2P = SHOOTER_V1_kP;
            sent2I = SHOOTER_V1_kI;
            sent2D = SHOOTER_V1_kD;
            sent2F = kF;
            kFUsed = kF;
        }
    }

    /** Ready = ON and the flywheel (average of both encoders) within buffer ticks/s of the target. */
    @Override
    public boolean isReadyToShoot(double buffer) {
        return isOn() && Math.abs(target - velocity) <= buffer;
    }

    private static void setMode(DcMotorEx m, boolean hubPid) {
        m.setPower(0);
        m.setMode(hubPid ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public String modeText1() { return runaway1 ? "SOFTWARE (runaway tripped!)" : hub1 ? "HUB PID" : "SOFTWARE"; }
    public String modeText2() { return runaway2 ? "SOFTWARE (runaway tripped!)" : hub2 ? "HUB PID" : "SOFTWARE"; }

    /** Same software PIDF as ShooterSubsystem (used for a motor that is not on the hub PID). */
    private static class SoftPidf {
        private final ElapsedTime timer = new ElapsedTime();
        private double sum = 0, lastError = 0;
        private boolean first = true;

        void reset() {
            sum = 0;
            lastError = 0;
            first = true;
        }

        double update(double target, double measured, double kP, double kI, double kD, double kF) {
            double dt = timer.seconds();
            timer.reset();
            double error = target - measured;
            if (first) {
                dt = 0;
                lastError = error;
                first = false;
            }
            if (dt > 0) sum += error * dt;
            if (kI != 0) {
                double limit = SHOOTER_I_MAX / Math.abs(kI);
                sum = Range.clip(sum, -limit, limit);
            }
            double d = dt > 0 ? (error - lastError) / dt : 0;
            lastError = error;
            return kP * error + kI * sum + kD * d + kF * target;
        }
    }
}
