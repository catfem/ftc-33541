package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.control.PIDFController;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Flywheel shooter: PIDF velocity control (RPM) with battery-voltage compensation.
 *
 * With MODEL_CONTROL the gains come from the saved {@link FlywheelModel}, and a burst takes
 * over the power with {@link #setPlannedPower(double)} (start speed, full power for pollen 2-4).
 */
public class Shooter {

    private final DcMotorEx motor;

    private final PIDFController pidf;
    private final ElapsedTime inToleranceTimer = new ElapsedTime();
    public final FlywheelModel model;

    private boolean enabled = false;
    private double targetRpm = 0;
    private double currentRpm = 0;
    private double power = 0;
    private double voltage = NOMINAL_VOLTAGE;
    private boolean wasInTolerance = false;
    private double plannedPower = Double.NaN;   // burst plan; NaN = normal PIDF

    public Shooter(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, SHOOTER);
        setupMotor(motor, REVERSE_SHOOTER);

        // Saved model / gains / speeds.
        ShooterGainStore.load();
        model = new FlywheelModel();
        if (MODEL_CONTROL) model.applyGains();

        pidf = new PIDFController(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF, SHOOTER_KS);
        pidf.setOutputRange(0.0, 1.0); // never drive a flywheel backwards
        pidf.setIntegralLimit(0.15);
        pidf.setDerivativeFilter(0.8);
    }

    private static void setupMotor(DcMotorEx m, boolean reverse) {
        m.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, don't brake the flywheel
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // We run our own control, so the hub just applies raw power; we only read the encoder.
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // ------------------------------------------------------------------ commands

    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 320, SHOOTER_MAX_RPM);
        enabled = targetRpm > 0;
    }

    public void adjustTargetRpm(double delta) {
        setTargetRpm(targetRpm + delta);
    }

    /** Power planned by a burst (0..1) for this loop, or NaN for normal speed control. */
    public void setPlannedPower(double p) {
        if (!Double.isNaN(plannedPower) && Double.isNaN(p)) pidf.reset();   // smooth hand-back
        plannedPower = p;
    }

    public void stop() {
        enabled = false;
        targetRpm = 0;
        plannedPower = Double.NaN;
        pidf.reset();
    }

    // ------------------------------------------------------------------ loop

    /** Call once per loop, after the bulk cache has been cleared. */
    public void update(double batteryVoltage) {
        currentRpm = readRpm();
        voltage = batteryVoltage > 1 ? batteryVoltage : NOMINAL_VOLTAGE;

        if (MODEL_CONTROL) model.applyGains();

        pidf.setCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF, SHOOTER_KS);

        if (!enabled) {
            power = 0;
            pidf.reset();
        } else if (!Double.isNaN(plannedPower)) {
            power = Range.clip(plannedPower, 0.0, 1.0);
        } else {
            double voltageScale = NOMINAL_VOLTAGE / voltage;
            // The PIDF works in 12 V power, so its limit is V/12, not 1: clipping it at 1 and
            // then scaling capped a fresh 14 V battery at ~86% power (logs 16 Dec 2026: the
            // flywheel sat at ~4900 and could never reach 5000).
            pidf.setOutputRange(0.0, voltage / NOMINAL_VOLTAGE);
            power = Range.clip(pidf.calculate(targetRpm, currentRpm) * voltageScale, 0.0, 1.0);
        }

        motor.setPower(power);

        boolean inTol = enabled && Math.abs(targetRpm - currentRpm) <= SHOOTER_TOLERANCE_RPM;
        if (inTol && !wasInTolerance) inToleranceTimer.reset();
        wasInTolerance = inTol;
    }

    private double readRpm() {
        // abs(): the flywheel only ever spins one way, so a backwards-counting encoder
        // (encoder wiring / motor type) must not read as negative speed.
        return Math.abs(motor.getVelocity()) * 60.0 / SHOOTER_TICKS_PER_REV * SHOOTER_GEAR_RATIO;
    }

    // ------------------------------------------------------------------ state

    /** True once the flywheel has been within tolerance for SHOOTER_SETTLE_TIME. */
    public boolean isReady() {
        return enabled && wasInTolerance && inToleranceTimer.seconds() >= SHOOTER_SETTLE_TIME;
    }

    /** Plain-words shooter state, including WHY it is not ready yet. */
    public String getStatus() {
        if (!enabled) return "off";
        if (!Double.isNaN(plannedPower)) return "BURST (planned power)";
        if (isReady()) return "READY";
        double err = targetRpm - currentRpm;
        if (Math.abs(err) <= SHOOTER_TOLERANCE_RPM) return "settling";
        if (err > 0 && power >= 0.99) {
            return String.format(java.util.Locale.US,
                    "CAN'T REACH: %.0f rpm short at FULL power - lower target", err);
        }
        if (err > 0) return String.format(java.util.Locale.US, "spinning up (%.0f below)", err);
        return String.format(java.util.Locale.US, "too fast (%.0f above)", -err);
    }

    /**
     * Battery current of the shooter motor (A) at its last power: u x (u V - back-EMF) / R,
     * goBILDA 6000 rpm datasheet (MOTOR_*). Used to correct the battery reading between reads.
     */
    public double batteryAmps(double batteryVolts) { return batteryAmps(power, currentRpm, batteryVolts); }

    /** The same at any power and flywheel speed. */
    public static double batteryAmps(double power, double rpm, double batteryVolts) {
        double r = NOMINAL_VOLTAGE / MOTOR_STALL_AMPS;
        double wFree = MOTOR_FREE_RPM * 2 * Math.PI / 60;
        double ke = (NOMINAL_VOLTAGE - MOTOR_FREE_AMPS * r) / wFree;
        double w = rpm / SHOOTER_GEAR_RATIO * 2 * Math.PI / 60;
        return power * (power * batteryVolts - ke * w) / r;
    }

    public boolean isEnabled()      { return enabled; }
    public double getTargetRpm()    { return targetRpm; }
    public double getCurrentRpm()   { return currentRpm; }
    public double getPower()        { return power; }
    public double getVoltage()      { return voltage; }
}
