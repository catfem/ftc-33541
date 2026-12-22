package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.web.FieldStart;

/**
 * Where the robot was at the end of Auto, for the TeleOp after it. The Pinpoint goes on counting between the two OpModes, so what
 * the robot still rolled or was pushed is added. Not used when that is more than MAX_IN or MAX_RAD (somebody
 * took the robot away), or later than MAX_S after Auto: then TeleOp starts from its INIT spot as always.
 */
final class CarriedPose {

    static final double MAX_S = 60, MAX_IN = 12, MAX_RAD = Math.toRadians(40);

    private static double[] field, raw;          // {x, y, heading} on the field, and what the Pinpoint itself said then
    private static boolean blue;
    private static long at;

    private CarriedPose() { }

    static synchronized void save(double[] fieldPose, double[] pinpoint, boolean blueAlliance, long nowNs) {
        field = fieldPose;
        raw = pinpoint;
        blue = blueAlliance;
        at = nowNs;
    }

    /** Where the robot is now, or null. Only once: the TeleOp after that starts from its INIT spot. */
    static synchronized FieldStart take(double[] pinpoint, long nowNs) {
        double[] f = field, r = raw;
        field = null;
        if (f == null || (nowNs - at) * 1e-9 > MAX_S) return null;
        double dx = pinpoint[0] - r[0], dy = pinpoint[1] - r[1], dh = pinpoint[2] - r[2];
        if (!(Math.hypot(dx, dy) <= MAX_IN && Math.abs(dh) <= MAX_RAD)) return null;
        double c = Math.cos(f[2] - r[2]), s = Math.sin(f[2] - r[2]);
        return new FieldStart(f[0] + dx * c - dy * s, f[1] + dx * s + dy * c, f[2] + dh);
    }

    static synchronized boolean isBlue() { return blue; }
}
