package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * General purpose PIDF controller (FTC 33541).
 *
 * output = kP * error
 *        + kI * integral(error)
 *        + kD * d(error)/dt          (low-pass filtered)
 *        + kF * target               (velocity feedforward)
 *        + kS * sign(target)         (static friction feedforward)
 *
 * Call {@link #calculate(double, double)} once per loop. The time step is measured
 * internally, so loop time changes do not change the tuning.
 */
public class PIDFController {

    private double kP, kI, kD, kF, kS;

    /** Max absolute value of the integral term contribution (anti-windup). */
    private double integralLimit = 0.25;

    /** 0 = no filtering, closer to 1 = heavier filtering of the derivative term. */
    private double derivativeFilter = 0.7;

    private double outputMin = -1.0;
    private double outputMax = 1.0;

    private final ElapsedTime timer = new ElapsedTime();
    private boolean firstRun = true;
    private double integral = 0;
    private double lastError = 0;
    private double filteredDerivative = 0;
    private double lastTarget = Double.NaN;

    private double lastErrorValue = 0;
    private double lastOutput = 0;

    public PIDFController(double kP, double kI, double kD, double kF) {
        this(kP, kI, kD, kF, 0);
    }

    public PIDFController(double kP, double kI, double kD, double kF, double kS) {
        setCoefficients(kP, kI, kD, kF, kS);
    }

    public void setCoefficients(double kP, double kI, double kD, double kF, double kS) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.kS = kS;
    }

    public void setIntegralLimit(double limit) {
        this.integralLimit = Math.abs(limit);
    }

    public void setDerivativeFilter(double alpha) {
        this.derivativeFilter = Range.clip(alpha, 0.0, 0.99);
    }

    public void setOutputRange(double min, double max) {
        this.outputMin = min;
        this.outputMax = max;
    }

    /** Clears the integral and derivative history (call when re-enabling). */
    public void reset() {
        firstRun = true;
        integral = 0;
        lastError = 0;
        filteredDerivative = 0;
        lastTarget = Double.NaN;
        timer.reset();
    }

    public double calculate(double target, double measured) {
        double error = target - measured;
        double dt = timer.seconds();
        timer.reset();

        // A new setpoint makes the old integral meaningless.
        if (Double.isNaN(lastTarget) || target != lastTarget) {
            integral = 0;
        }
        lastTarget = target;

        if (firstRun || dt <= 0 || dt > 0.5) {
            // No valid history yet (or the loop stalled): skip I and D this cycle.
            firstRun = false;
            lastError = error;
            dt = 0;
        }

        double derivative = 0;
        if (dt > 0) {
            if (kI != 0) {
                integral += error * dt;
                double maxIntegral = integralLimit / Math.abs(kI);
                integral = Range.clip(integral, -maxIntegral, maxIntegral);
            }
            double rawDerivative = (error - lastError) / dt;
            filteredDerivative = derivativeFilter * filteredDerivative
                    + (1 - derivativeFilter) * rawDerivative;
            derivative = filteredDerivative;
        }
        lastError = error;

        double feedforward = kF * target + kS * Math.signum(target);
        double output = kP * error + kI * integral + kD * derivative + feedforward;

        lastErrorValue = error;
        lastOutput = Range.clip(output, outputMin, outputMax);
        return lastOutput;
    }

    public double getLastError() {
        return lastErrorValue;
    }

    public double getLastOutput() {
        return lastOutput;
    }
}
