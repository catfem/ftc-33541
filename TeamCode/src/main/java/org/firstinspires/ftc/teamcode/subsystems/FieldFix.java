package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.web.FieldStart;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Puts the robot on the field with the hive's tags (HiveTags), and keeps it there (23 Dec 2026).
 *
 * The pods count from where the robot stood at INIT ("odometry frame"); this is where that frame lies on the field:
 * field = the odometry frame turned by rot, then moved by (x, y).
 *
 *  - THE FIRST TIME it takes LL_FIRST pictures. If they say about what the start spot says (LL_START_IN, LL_START_DEG), the start's
 *    heading is kept: a robot that stands flat on a wall is straighter than the tags can tell. Without a start from the web page or
 *    Auto that is any of the four places with the back on the wall, facing a hive: the tags say which. If not, the
 *    robot doesn't stand where INIT thinks, and the tags' own word counts.
 *  - STANDING THERE AT INIT, back on the wall, it also learns how much too far the camera reads and how much it is turned
 *    (tooFar, turned; kept for the next OpModes). So the speed at the wall stays exactly the tuned one.
 *  - AFTER THAT every picture takes LL_GAIN of the difference, so the shot distance and the aim follow the hive itself, not
 *    what the pods added up. The heading stays the gyro's, only very slowly corrected.
 *  - A picture more than LL_JUMP_IN off is not believed, until LL_AGAIN of them in a row say so (the robot was carried, or a pod slipped).
 *
 * No hardware in here. Inches, radians.
 */
public class FieldFix {

    /** The camera reads this much too far (in), and turned by this much (rad): learned at INIT with the back on the wall. */
    private static double tooFar = 0, turned = 0;

    private FieldStart start = null;
    private boolean onlyNear = false;
    private double rot = 0, x = 0, y = 0;
    private boolean onField = false, elsewhere = false;
    private int pictures = 0, fixes = 0, apart = 0, facing = 0;
    private double sumC = 0, sumS = 0, off = 0;
    private double[] says = null;

    /**
     * Where the robot stands at INIT (null: back on the wall, facing a hive). onlyNear (Auto): if the tags say
     * something else they are not used at all; the path starts where the robot was put.
     */
    public void setStart(FieldStart start, boolean onlyNear) {
        boolean same = this.start == null || start == null ? this.start == start
                : Math.abs(this.start.x - start.x) + Math.abs(this.start.y - start.y) + Math.abs(this.start.heading - start.heading) < 1e-6;
        if (same && this.onlyNear == onlyNear) return;
        this.start = start;
        this.onlyNear = onlyNear;
        onField = elsewhere = false;
        rot = x = y = 0;
        facing = apart = 0;
        again();
    }

    private void again() { pictures = 0; sumC = sumS = 0; }

    /**
     * A picture with tags that can be used.
     * @param ox, oy, oh  the odometry's pose when it was taken
     * @param atInit      the robot hasn't been driven yet
     * @return the robot's place on the field changed
     */
    public boolean picture(HiveTags tags, double ox, double oy, double oh, boolean atInit) {
        if (tags.getUsed() == 0) return false;
        double h = tags.getHeading();
        if (!onField) {
            if (Double.isNaN(h)) return false;
            sumC += Math.cos(h - oh);
            sumS += Math.sin(h - oh);
            if (++pictures < LL_FIRST) return false;
            boolean put = first(tags, ox, oy, oh, atInit);
            again();
            return put;
        }
        double[] p = tags.robotAt(oh + rot, tooFar);
        double ex = p[0] - toX(ox, oy), ey = p[1] - toY(ox, oy);
        off = Math.hypot(ex, ey);
        if (off > LL_JUMP_IN) {
            if (onlyNear) return false;
            if (!Double.isNaN(h)) { sumC += Math.cos(h - oh); sumS += Math.sin(h - oh); pictures++; }
            if (++apart < LL_AGAIN || pictures < LL_FIRST) return false;
            double cam = Math.atan2(sumS, sumC) - turned;
            if (Math.abs(wrap(cam - rot)) > Math.toRadians(LL_START_DEG)) rot = cam;
            put(tags.robotAt(oh + rot, tooFar), ox, oy);
            apart = 0;
            again();
            return true;
        }
        if (apart > 0) { apart = 0; again(); }
        if (!Double.isNaN(h)) {                              // turned about the robot, so its place stays
            double fx = toX(ox, oy), fy = toY(ox, oy);
            rot += LL_HEADING_GAIN * wrap(h - turned - oh - rot);
            put(new double[]{fx, fy}, ox, oy);
        }
        x += LL_GAIN * ex;
        y += LL_GAIN * ey;
        fixes++;
        return true;
    }

    private boolean first(HiveTags tags, double ox, double oy, double oh, boolean atInit) {
        double cam = Math.atan2(sumS, sumC), best = LL_START_IN;
        double[] near = null;
        for (double[] s : start != null ? new double[][]{{start.x, start.y, start.heading}} : walls()) {
            if (Math.abs(wrap(cam - s[2])) > Math.toRadians(LL_START_DEG)) continue;
            double c = Math.cos(s[2]), n = Math.sin(s[2]), sx = s[0] + ox * c - oy * n, sy = s[1] + ox * n + oy * c;
            double[] p = tags.robotAt(oh + s[2], 0);
            if (Math.hypot(p[0] - sx, p[1] - sy) > best) continue;
            best = Math.hypot(p[0] - sx, p[1] - sy);
            near = new double[]{s[0], s[1], s[2], sx, sy, p[0], p[1]};
        }
        if (near == null) {
            double[] p = tags.robotAt(cam - turned + oh, tooFar);
            says = new double[]{p[0], p[1], wrap(cam - turned + oh)};
            elsewhere = true;
            if (onlyNear) return false;
            rot = cam - turned;
            put(p, ox, oy);
            return true;
        }
        elsewhere = false;
        facing = start != null ? 0 : near[1] > 0 ? 1 : -1;
        rot = near[2];
        if (atInit && onWall(near)) {
            double[] m = tags.middle();
            double dx = m[0] - near[5], dy = m[1] - near[6], far = Math.hypot(dx, dy);
            tooFar = Math.max(-LL_TOO_FAR_IN, Math.min(LL_TOO_FAR_IN, ((near[3] - near[5]) * dx + (near[4] - near[6]) * dy) / far));
            turned = wrap(cam - rot);
        }
        put(tags.robotAt(oh + rot, tooFar), ox, oy);
        return true;
    }

    /** The four places with the back on the wall, facing a hive: {x, y, heading}. */
    private static double[][] walls() {
        double x = SimShotDatabase.RED_INIT_X, y = SimShotDatabase.RED_INIT_Y;
        return new double[][]{{x, y, Math.PI}, {x, -y, Math.PI}, {-x, y, 0}, {-x, -y, 0}};
    }

    private static boolean onWall(double[] s) {
        return Math.abs(Math.abs(s[0]) - SimShotDatabase.RED_INIT_X) < 1.5 && Math.abs(Math.sin(s[2])) < 0.05 && s[0] * Math.cos(s[2]) < 0;
    }

    /** The robot is at p on the field now. */
    private void put(double[] p, double ox, double oy) {
        x = p[0] - (ox * Math.cos(rot) - oy * Math.sin(rot));
        y = p[1] - (ox * Math.sin(rot) + oy * Math.cos(rot));
        onField = true;
    }

    /** An odometry-frame point on the field. */
    public double toX(double ox, double oy) { return ox * Math.cos(rot) - oy * Math.sin(rot) + x; }
    public double toY(double ox, double oy) { return ox * Math.sin(rot) + oy * Math.cos(rot) + y; }
    /** Where the odometry frame lies on the field. */
    public double getRot() { return rot; }
    public double getX() { return x; }
    public double getY() { return y; }

    public boolean isOnField() { return onField; }
    /** The last picture was this far off (in). */
    public double getOff() { return off; }
    /** The hive the robot faces from its INIT spot at the wall: -1 red, +1 blue, 0 not known. */
    public int getFacing() { return facing; }
    /** The tags put it somewhere else than the start spot: {x, y, heading}, or null. */
    public double[] getElsewhere() { return elsewhere ? says : null; }

    /** For the Driver Station. */
    public String describe() {
        String learned = tooFar == 0 && turned == 0 ? "" : String.format(Locale.US, " | reads %+.1f in, %+.1f deg", tooFar, Math.toDegrees(turned));
        return onField ? String.format(Locale.US, "on the field, last %.1f in off, %d fixes%s", off, fixes, learned)
                : elsewhere ? String.format(Locale.US, "NOT USED: it sees the robot at x %.0f, y %.0f, %.0f deg", says[0], says[1], Math.toDegrees(says[2]))
                : "looks for the hive's tags";
    }

    static void forgetLearned() { tooFar = turned = 0; }
    static double getTooFar() { return tooFar; }

    private static double wrap(double a) { return Math.IEEEremainder(a, 2 * Math.PI); }
}
