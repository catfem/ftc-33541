package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Physics model of the shooter flywheel (DC motor + inertia), RPM units:
 *
 *     dw/dt = A * u * (V / 12)  -  B * w / 1000  -  C          (rpm per second)
 *
 *   u = motor power 0..1, V = battery volts, w = flywheel RPM.
 *   A = acceleration at full power from standstill, B/1000 = 1 / time constant, C = friction.
 *
 * FIXED while the robot runs: the saved model (MODEL_A/B/C, written only by the shooter
 * calibration), or the CAD prior when none is saved. It gives the PIDF gains (kF = 1 / free
 * speed, kS = friction, kP from the wanted response time), the power that holds or reaches a
 * speed, and the prediction the pollen detector compares the real speed against.
 */
public class FlywheelModel {

    private double a, b, c;
    private boolean fromSaved;

    /** The saved model (RobotConstants MODEL_*), else the CAD prior. */
    public FlywheelModel() {
        reload();
    }

    /** A given model (calibrator / PC simulation): touches no RobotConstants. */
    public FlywheelModel(double a, double b, double c) {
        this.a = a;
        this.b = b;
        this.c = c;
        fromSaved = true;
    }

    /** The same flywheel with a motor that pushes s times as hard (AutoAdjust). */
    public FlywheelModel withStrength(double s) { return new FlywheelModel(a * s, b, c); }

    /** Rpm per second the motor adds at this power, and what drag and friction take at this speed. */
    public double push(double power, double voltage) { return a * power * voltage / NOMINAL_VOLTAGE; }
    public double drag(double rpm) { return b * rpm / 1000 + c; }

    /** Takes MODEL_* again (after a calibration changed them). */
    public void reload() {
        double c0 = Math.max(0, MODEL_C);                   // friction can't be negative
        fromSaved = valid(MODEL_A, MODEL_B, c0);
        if (fromSaved) {
            a = MODEL_A;
            b = MODEL_B;
            c = c0;
        } else {
            // CAD prior: time constant and free speed from the inertia and the motor datasheet.
            double tau = priorTau();
            b = 1000.0 / tau;
            a = priorFreeRpm() / tau / 0.98;                // 0.98: ~2% power of friction below
            c = 0.02 * a;
        }
    }

    /** Time constant (s) of the shooter from the CAD inertia and the motor datasheet. */
    public static double priorTau() {
        double ratio = SHOOTER_GEAR_RATIO;
        double j = SHOOTER_INERTIA_GCM2 * 1e-7 / (ratio * ratio);        // kg*m^2 at the motor
        double r = NOMINAL_VOLTAGE / MOTOR_STALL_AMPS;                     // ohm
        double kt = MOTOR_STALL_TORQUE_NM / MOTOR_STALL_AMPS;              // N*m/A
        double wFree = MOTOR_FREE_RPM * 2 * Math.PI / 60;                  // rad/s
        double ke = (NOMINAL_VOLTAGE - MOTOR_FREE_AMPS * r) / wFree;       // V*s/rad
        return j * r / (kt * ke);
    }

    /** Free speed (RPM at the flywheel, full power, 12 V) expected from the CAD. */
    public static double priorFreeRpm() {
        return MOTOR_FREE_RPM * SHOOTER_GEAR_RATIO * SHOOTER_DRIVE_EFFICIENCY;
    }

    /** True for a model a real flywheel can have (the calibrator rejects anything else). */
    public static boolean valid(double a, double b, double c) {
        if (a <= 0 || b <= 0) return false;
        double tau = 1000.0 / b, free = (a - c) * 1000.0 / b, ks = c / a;
        return tau > 0.05 && tau < 3 && free > 2500 && free < 9000 && ks > -0.02 && ks < 0.3;
    }

    /** Time constant (s). */
    public double tau() { return 1000.0 / b; }
    /** RPM at full power, 12 V. */
    public double freeRpm() { return (a - c) * 1000.0 / b; }
    /** Power needed just to overcome friction. */
    public double frictionPower() { return c / a; }

    /** Power (at NOMINAL_VOLTAGE) that holds the flywheel at rpm. */
    public double holdPower(double rpm) { return (b * rpm / 1000.0 + c) / a; }

    /** kF = 1 / (RPM per unit power), kS = friction, kP from SHOOTER_RESPONSE_TAU. */
    public double kF() { return b / 1000.0 / a; }
    public double kS() { return Math.max(0, frictionPower()); }
    public double kP() {
        // P-control on a first-order plant: closed-loop tau = tau / (1 + kP * A * tau).
        double k = (tau() / SHOOTER_RESPONSE_TAU - 1) / (a * tau());
        return Math.max(MODEL_KP_MIN, Math.min(MODEL_KP_MAX, k));
    }

    /** Writes the model's gains into RobotConstants (the shooter PIDF reads them every loop). */
    public void applyGains() {
        SHOOTER_KF = kF();
        SHOOTER_KS = kS();
        SHOOTER_KP = kP();
        SHOOTER_KI = 0;
        SHOOTER_KD = 0;
    }

    /**
     * The constant power that brings the flywheel from rpmNow to aimRpm in exactly secondsLeft
     * seconds (clipped to 0..1): full power when the recovery needs it, less when it would
     * overshoot.
     */
    public double powerToReach(double aimRpm, double rpmNow, double secondsLeft, double voltage) {
        double k = b / 1000.0;                                       // 1 / tau
        double e = Math.exp(-k * Math.max(secondsLeft, 1e-3));
        double wInf = (aimRpm - rpmNow * e) / (1 - e);               // needed final speed
        double uV = (k * wInf + c) / a;                              // power at 12 V
        double u = uV * NOMINAL_VOLTAGE / Math.max(7, voltage);
        return Math.max(0, Math.min(1, u));
    }

    /** Speed the flywheel settles at with this power. */
    public double steadyRpm(double power, double voltage) {
        return (a * power * voltage / NOMINAL_VOLTAGE - c) / (b / 1000.0);
    }

    /** RPM the flywheel will have after holding power for seconds (prediction). */
    public double predict(double rpmNow, double power, double seconds, double voltage) {
        double k = b / 1000.0;
        double wInf = steadyRpm(power, voltage);
        if (wInf >= rpmNow) return wInf + (rpmNow - wInf) * Math.exp(-k * seconds);
        // Above the steady speed the motor doesn't brake: it coasts down (slowly).
        double floor = Math.max(wInf, SHOOTER_COAST_FLOOR_RPM);
        if (rpmNow <= floor) return rpmNow;
        return Math.max(wInf, floor + (rpmNow - floor) * Math.exp(-seconds / SHOOTER_COAST_TAU));
    }

    public String describe() {
        return String.format(Locale.US, "%s model: tau %.2fs  free %.0f rpm  friction %.3f",
                fromSaved ? "saved" : "CAD", tau(), freeRpm(), frictionPower());
    }
}
