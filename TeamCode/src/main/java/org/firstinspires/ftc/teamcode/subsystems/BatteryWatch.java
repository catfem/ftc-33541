package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Is the battery nearly empty? (team, 25 Dec 2026: "its voltage too low, the battery signal rgb doesn't flash")
 *
 * The light only flashed when the flywheel couldn't reach the speed for a burst any more (~11.4 V at rest). At 12.0 V it still can, so
 * nobody was told. Every battery sags while motors run, a full one too, so this only looks while nothing runs: BATTERY_QUIET_S after the
 * last motor stopped, the highest of READINGS readings. In between it remembers what it saw.
 */
public class BatteryWatch {

    /** The motors take less than this (A): nothing runs. The heading hold's little pushes stay below it. */
    private static final double QUIET_A = 1;
    /** One odd reading must not count. */
    static final int READINGS = 3;

    private double ranT = Double.NaN;                    // when a motor last ran
    private double highest = 0, rest = Double.NaN;
    private int readings = 0;
    private boolean low = false;

    /** Every loop: the time (s) and what the motors take now (A). */
    public void load(double t, double amps) {
        if (!Double.isNaN(ranT) && Math.abs(amps) < QUIET_A) return;
        ranT = t;
        readings = 0;
        highest = 0;
    }

    /** Every reading of the battery (V), after load(). */
    public void reading(double t, double volts) {
        if (Double.isNaN(ranT) || t - ranT < BATTERY_QUIET_S) return;
        highest = Math.max(highest, volts);
        if (++readings < READINGS) return;
        rest = highest;
        readings = 0;
        highest = 0;
        low = rest < BATTERY_LOW_V + (low ? BATTERY_LOW_BACK_V : 0);
    }

    /** Put in a full one. */
    public boolean isLow() { return low; }
    /** What it gave when nothing ran, the last time (V), NaN = not seen yet. */
    public double getRest() { return rest; }
}
