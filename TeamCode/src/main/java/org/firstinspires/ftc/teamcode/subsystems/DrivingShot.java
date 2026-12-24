package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * SHOOTING WHILE DRIVING: a pollen keeps the robot's speed, so in its 0.6-0.9 s of flight it drifts away from where it was aimed
 * (30 in/s sideways: ~18 in, past the hive). This says where to aim instead, and how fast the flywheel must turn. From simulated
 * flights with the launches fitted to the team's reports (tools/physim/driving_shots.cjs). What the reports of real bursts shot while
 * driving say comes on top (DrivingSpeed).
 *
 *  - Sideways: aimed that far beside the cell, against the drive; the speed is that of a place a little further off.
 *  - Away from the hive or at it: RPM more than standing there. From 0 to 55 deg beside the cell it is the same.
 *  - IN = how many of 100 go in at best. Close in and driving at the hive, or far out and driving away, few do at any speed.
 *
 * Nothing below SHOT_LEAD_FROM_IPS, all of it from twice that: the hold's small corrections must not swing the robot. (6 until 25 Dec
 * 2026: but with a burst asked for our robot drives only 5-7 in/s, so it shot nearly as if it stood. Driving at the hive at 6.5 in/s
 * from 29 in all 4 were LOW; from there ~130 rpm more are needed.)
 * No hardware in here. Field inches, + = left, radians.
 */
public final class DrivingShot {

    private static final double R0 = 28, R_STEP = 6, V0 = -60, V_STEP = 15;
    /** Rows: distance from the cell, from R0 every R_STEP in. Columns: speed away from it, from V0 every V_STEP in/s. */
    private static final short[][] RPM = {
            {1280, 1300, 760, 300, 0, -60, 100, 400, 800},
            {1160, 680, 300, 60, 0, 80, 340, 660, 1040},
            {480, 200, 20, -40, 0, 180, 460, 800, 1220},
            {60, -80, -140, -120, 0, 220, 520, 860, 1240},
            {-200, -280, -260, -180, 0, 240, 540, 880, 1120},
            {-360, -380, -300, -180, 0, 260, 580, 960, 940},
            {-500, -460, -360, -220, 0, 280, 600, 860, 20},
            {-620, -540, -420, -240, 0, 280, 640, 680, -140}};
    private static final short[][] IN = {
            {12, 33, 42, 58, 86, 99, 99, 84, 59},
            {57, 64, 76, 90, 99, 100, 95, 75, 54},
            {79, 85, 93, 98, 100, 99, 90, 69, 48},
            {91, 94, 98, 99, 100, 97, 83, 64, 46},
            {96, 98, 99, 100, 99, 93, 77, 58, 26},
            {98, 98, 99, 99, 98, 89, 72, 56, 5},
            {99, 99, 99, 99, 96, 84, 67, 38, 1},
            {99, 99, 99, 98, 93, 79, 64, 10, 0}};
    /** The share of its flight a drift towards or away counts for the aim, and one sideways for the speed. */
    private static final double ALONG = 0.9, SIDE_SPEED = 0.84;

    /** It drives (else everything is as standing: the places are the robot's own, rpm 0, in 1). */
    public final boolean driving;
    /** Aim at the cell from here: the robot's place with the drift added. */
    public final double aimX, aimY;
    /** The flywheel's speed is that of this place, and rpm more. */
    public final double speedX, speedY, rpm;
    /** Aimed this far beside the cell (rad, + = left of it). */
    public final double lead;
    /** So fast at the hive and to the left of it (in/s), as far as it counts. */
    public final double to, left;
    /** The share that goes in at best (0 to 1), of what goes in standing at the best place. */
    public final double in;

    /** @param vx its speed on the field (in/s)    @param cellX the cell's place */
    public DrivingShot(double x, double y, double vx, double vy, double cellX, double cellY) {
        double dx = cellX - x, dy = cellY - y, r = Math.hypot(dx, dy), v = Math.hypot(vx, vy);
        driving = r >= 6 && v > SHOT_LEAD_FROM_IPS;
        if (!driving) {
            aimX = speedX = x;
            aimY = speedY = y;
            rpm = lead = to = left = 0;
            in = 1;
            return;
        }
        dx /= r;
        dy /= r;
        double all = Math.min(1, v / SHOT_LEAD_FROM_IPS - 1);
        to = all * (vx * dx + vy * dy);
        left = all * (vy * dx - vx * dy);
        double along = 0, side = 0, far = r;
        for (int i = 0; i < 4; i++) {                        // it flies longer from further off
            double t = flightS(far);
            along = Math.min(ALONG * t * to, Math.max(0, r - 15));
            side = t * left;
            far = Math.hypot(r - along, side);
        }
        lead = Math.atan2(-side, r - along);
        aimX = x + along * dx - side * dy;
        aimY = y + along * dy + side * dx;
        speedX = x - SIDE_SPEED * side * dy;
        speedY = y + SIDE_SPEED * side * dx;
        double from = Math.hypot(r, SIDE_SPEED * side);
        rpm = rpm(from, to);
        in = table(IN, from, -to) / 100;
    }

    /** RPM more than standing, from this far away when it drives this fast at the hive. */
    static double rpm(double from, double to) { return table(RPM, from, -to); }

    /** How long a pollen flies that comes down this far away (s). */
    static double flightS(double r) { return 0.58 + 0.008 * Math.max(0, Math.min(r, 90) - 42); }

    private static double table(short[][] t, double r, double v) {
        double a = Math.max(0, Math.min(t.length - 1, (r - R0) / R_STEP)), b = Math.max(0, Math.min(t[0].length - 1, (v - V0) / V_STEP));
        int i = Math.min((int) a, t.length - 2), j = Math.min((int) b, t[0].length - 2);
        a -= i;
        b -= j;
        return (1 - a) * ((1 - b) * t[i][j] + b * t[i][j + 1]) + a * ((1 - b) * t[i + 1][j] + b * t[i + 1][j + 1]);
    }
}
