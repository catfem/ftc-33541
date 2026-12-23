package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * How fast the supply (or the intake, the same motor) really turns after its power changed, how far it has moved the line of
 * pollen, and what it draws from the battery.
 *
 * Every pollen needs about the same travel, but not the same time: the motor needs SUPPLY_SPIN_S to get up to speed at every
 * start, and turns slower on a low battery. 45 real bursts (23 Dec 2026) with and without the intake's push: 126 / 101 / 92 /
 * 117 ms and 126 / 131 / 110 / 113 ms of supply running up to pollen 1-4, but both times about 70 ms at full speed and 12 V.
 *
 * Plain Java: the simulator runs it too.
 */
public class FeedMotor {

    private double speed, moved, power, last = Double.NaN;

    /** Every loop. power: what the motor gets from now on (its size counts); volts: the battery since the last call. */
    public void update(double now, double power, double volts) {
        double dt = now - last;
        if (dt > 0 && dt < 0.5) for (double h = 0.002; dt > 0; dt -= h) step(Math.min(h, dt), volts);
        last = now;
        this.power = Math.abs(power);
    }

    private void step(double dt, double volts) {
        double to = power * volts / NOMINAL_VOLTAGE;
        speed += (to - speed) * Math.min(1, dt / (to > speed ? SUPPLY_SPIN_S : SUPPLY_STOP_S));
        moved += speed * dt;
    }

    /** How far it has moved the line in all: seconds at full speed on 12 V. */
    public double getMoved() { return moved; }

    /** What it takes from the battery now (A): most while it starts. A stopped motor brakes in itself. */
    public double amps() { return amps(power, speed); }

    private static double amps(double power, double speed) {
        return power < 0.02 ? 0 : power * (SUPPLY_START_AMPS * Math.max(0, power - speed) + SUPPLY_RUN_AMPS);
    }

    /**
     * If it starts now at full power: {seconds until the line has moved this far, the flywheel's speed then} with the
     * flywheel at full power up to `most`. volts: the battery now; push: the intake's power meanwhile (it starts too).
     */
    public double[] arrive(double far, FlywheelModel flywheel, double rpm, double most, double volts, double push) {
        double dt = 0.004, t = 0, s = speed, p = 0, m = 0, before = amps();
        while (m < far && t < 0.4) {
            double v = volts - BATTERY_OHMS * (amps(1, s) + amps(push, p) - before);
            s += (v / NOMINAL_VOLTAGE - s) * dt / SUPPLY_SPIN_S;
            p += (push - p) * dt / SUPPLY_SPIN_S;
            m += s * dt;
            t += dt;
            if (rpm < most) rpm = Math.min(most, flywheel.predict(rpm, 1, dt, v));
        }
        return new double[]{t, rpm};
    }
}
