package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.web.FieldStart;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Puts the robot on the field with the hive's tags (HiveTags), and keeps it there (23 Dec 2026; the camera is trusted since 24 Dec).
 *
 * The pods count from where the robot stood at INIT ("odometry frame"); this is where that frame lies on the field:
 * field = the odometry frame turned by rot, then moved by (x, y).
 *
 * THE CAMERA IS TRUSTED WHERE THE ROBOT IS (team, 24 Dec 2026: odometry needs a trusted starting point, the camera doesn't):
 *  - THE START: LL_FIRST pictures that agree with each other say where the robot stands. The start spot only helps with what the camera
 *    can't tell well: its heading is kept if the camera's is within LL_START_DEG of it. No start spot chosen: any of the four places with the
 *    back on the wall, facing a hive (the tags say which), or anywhere else that the hive can be seen from.
 *  - AFTER THAT every picture takes LL_GAIN of the difference, so the shot distance and the aim follow the hive itself, not
 *    what the pods added up. The heading stays the gyro's, corrected by a long average of the camera's.
 *  - A picture more than LL_JUMP_IN off is not believed, until LL_AGAIN of them in a row say so (the robot was carried, or a pod slipped).
 *
 * IS IT NOT SURE, THE PICTURE DOESN'T COUNT (doubt): the pods go on alone from the last sure place, or from the start spot.
 *
 * THE CAMERA'S OWN ERROR (how much too far it reads, how much it is turned) is learned with the back on the wall at INIT and kept
 * (takeLearned / setLearned). The first time the wall is all there is to go by. Later: beyond the wall the robot can't be, so that is the camera's
 * error; a little off the wall changes it a little; LL_AT_WALL_IN off the wall or more = the robot doesn't stand there, nothing is learned.
 *
 * No hardware in here. Inches, radians.
 */
public class FieldFix {

    /** The camera reads this much too far (in), is turned by this much (rad), and has the tags this much too high (in). */
    private static double tooFar = LL_READS_FAR_IN, turned = 0, high = LL_READS_HIGH_IN;
    /** It was learned at a wall (else: the numbers of 23 Dec). */
    private static boolean learned = false;
    private static boolean toSave = false;

    private FieldStart start = null;
    private boolean onlyNear = false, byWall = false, taught = false;
    private double rot = 0, x = 0, y = 0;
    private boolean onField = false, elsewhere = false;
    private int pictures = 0, fixes = 0, headings = 0, apart = 0, facing = 0, sagged = 0, unsure = 0;
    private double sumC = 0, sumS = 0, sumHigh = 0, off = 0, moved = 0, movedDeg = 0;
    private double firstRot = 0, minTurn, maxTurn, minX, maxX, minY, maxY, minHigh, maxHigh;
    private double[] says = null;
    private String doubt = null, notFirst = null;            // notFirst: why its place at the start isn't used

    /**
     * Where the robot stands at INIT (null: back on the wall, facing a hive). onlyNear (Auto): the tags may move it by LL_AUTO_IN at
     * most; if they say something else they are not used at all, the path starts where the robot was put.
     */
    public void setStart(FieldStart start, boolean onlyNear) {
        boolean same = this.start == null || start == null ? this.start == start
                : Math.abs(this.start.x - start.x) + Math.abs(this.start.y - start.y) + Math.abs(this.start.heading - start.heading) < 1e-6;
        if (same && this.onlyNear == onlyNear) return;
        this.start = start;
        this.onlyNear = onlyNear;
        fromTheStart();
    }

    /** The driver says before START: it stands flat with its back on the wall. The camera's error is learned anew from that. */
    public void setByWall() {
        byWall = true;
        taught = false;
        fromTheStart();
    }

    private void fromTheStart() {
        onField = elsewhere = false;
        notFirst = null;
        rot = x = y = moved = movedDeg = 0;
        facing = apart = 0;
        off = 0;
        again();
    }

    private void again() {
        pictures = sagged = 0;
        sumC = sumS = sumHigh = 0;
        minX = minY = minHigh = minTurn = 1e9;
        maxX = maxY = maxHigh = maxTurn = -1e9;
    }

    { again(); }

    /**
     * A picture with tags that can be used.
     * @param ox, oy, oh  the odometry's pose when it was taken
     * @param atInit      the robot hasn't been driven yet
     * @return the robot's place on the field changed
     */
    public boolean picture(HiveTags tags, double ox, double oy, double oh, boolean atInit) {
        if (tags.getUsed() == 0) {
            doubt = tags.getSeen() > 0 ? "the hive tips, or the camera moved in its mount" : null;
            if (doubt != null) unsure++;
            return false;
        }
        boolean agree = tags.leaveOut(onField && apart == 0 ? oh + rot : Double.NaN);
        boolean sag = Math.abs(tags.getHeightOff() - high) > LL_SURE_HIGH_IN;
        doubt = doubt(tags, ox, oy, oh, sag && (onField || !atInit));
        if (doubt == null && !agree) doubt = "one of the " + tags.getUsed() + " tags is wrong, and it can't tell which";
        if (doubt != null) {
            unsure++;
            return false;
        }
        double h = tags.getHeading();
        if (!onField) {
            doubt = notFirst;
            return !Double.isNaN(h) && collect(tags, ox, oy, oh, sag) && first(tags, ox, oy, oh, atInit);
        }
        double[] p = tags.robotAt(oh + rot, tooFar);
        double ex = p[0] - toX(ox, oy), ey = p[1] - toY(ox, oy);
        off = Math.hypot(ex, ey);
        if (off > LL_JUMP_IN) {
            boolean enough = !Double.isNaN(h) && collect(tags, ox, oy, oh, false);
            if (++apart < LL_AGAIN || !enough) return false;
            double cam = Math.atan2(sumS, sumC) - turned;
            if (Math.abs(wrap(cam - rot)) > Math.toRadians(LL_START_DEG)) {
                if (pictures < LL_ALONE) return false;       // against the gyro
                turnTo(cam);
            }
            put(tags.robotAt(oh + rot, tooFar), ox, oy);
            apart = 0;
            again();
            return true;
        }
        if (apart > 0) { apart = 0; again(); }
        if (!Double.isNaN(h)) {                              // turned about the robot, so its place stays
            double fx = toX(ox, oy), fy = toY(ox, oy);
            rot += Math.max(LL_HEADING_GAIN, 1 / (LL_HEADING_FIRST + headings++)) * wrap(h - turned - oh - rot);
            put(new double[]{fx, fy}, ox, oy);
        }
        x += LL_GAIN * ex;
        y += LL_GAIN * ey;
        fixes++;
        return true;
    }

    /** Why this picture can't be trusted, null = it can. */
    private String doubt(HiveTags tags, double ox, double oy, double oh, boolean sag) {
        if (tags.getUsed() < LL_SURE_TAGS) return "it sees only " + tags.getUsed() + " tag" + (tags.getUsed() == 1 ? "" : "s");
        if (tags.getFit() > LL_SURE_FIT_IN) return String.format(Locale.US, "the tags don't fit together (%.1f in)", tags.getFit());
        if (sag) return String.format(Locale.US, "the tags look %+.1f in higher than before: the hive tips, or the camera moved in its mount", tags.getHeightOff() - high);
        if (!onField) return null;
        double wrong = Math.toDegrees(wrap(tags.getHeading() - turned - oh - rot));
        if (Math.abs(wrong) > LL_SURE_DEG && apart == 0) {                    // (further off altogether: carried, LL_AGAIN decides)
            double[] at = tags.robotAt(oh + rot, tooFar);
            if (Math.hypot(at[0] - toX(ox, oy), at[1] - toY(ox, oy)) <= LL_JUMP_IN) return String.format(Locale.US, "the tags look turned by %.0f deg", wrong);
        }
        double[] p = tags.robotAt(oh + rot, tooFar);
        return outside(p[0], p[1], oh + rot) ? String.format(Locale.US, "it would stand outside the field (x %.0f, y %.0f)", p[0], p[1]) : null;
    }

    private static boolean outside(double px, double py, double h) {
        double half = FIELD_SIZE_IN / 2 + LL_SURE_OUTSIDE_IN;
        return px + FieldWalls.reach(-h) > half || -px + FieldWalls.reach(Math.PI - h) > half
                || py + FieldWalls.reach(Math.PI / 2 - h) > half || -py + FieldWalls.reach(-Math.PI / 2 - h) > half;
    }

    /** Pictures that must agree with each other before they put the robot somewhere. @return there are enough */
    private boolean collect(HiveTags tags, double ox, double oy, double oh, boolean sag) {
        double h = tags.getHeading(), up = tags.getHeightOff();
        if (pictures == 0) firstRot = h - oh;
        double c = Math.cos(firstRot), s = Math.sin(firstRot);                // where the frame would lie, turned as the first one said
        double[] p = tags.robotAt(oh + firstRot, tooFar);
        double fx = p[0] - (ox * c - oy * s), fy = p[1] - (ox * s + oy * c);
        minX = Math.min(minX, fx); maxX = Math.max(maxX, fx);
        minY = Math.min(minY, fy); maxY = Math.max(maxY, fy);
        minHigh = Math.min(minHigh, up); maxHigh = Math.max(maxHigh, up);
        double turn = wrap(h - oh - firstRot);
        minTurn = Math.min(minTurn, turn); maxTurn = Math.max(maxTurn, turn);
        if (Math.max(maxHigh - minHigh, Math.max(maxX - minX, maxY - minY)) > LL_SURE_STEADY_IN || maxTurn - minTurn > Math.toRadians(LL_SURE_DEG)) {
            again();
            doubt = "its pictures don't agree with each other";
            unsure++;
            return false;
        }
        sumC += Math.cos(h - oh);
        sumS += Math.sin(h - oh);
        sumHigh += up;
        if (sag) sagged++;
        return ++pictures >= LL_FIRST;
    }

    private boolean first(HiveTags tags, double ox, double oy, double oh, boolean atInit) {
        double seen = Math.atan2(sumS, sumC), up = sumHigh / pictures, in = onlyNear || byWall || !atInit ? LL_AUTO_IN : LL_START_IN, deg = onlyNear ? LL_AUTO_DEG : LL_START_DEG;
        boolean sag = 2 * sagged > pictures;                 // (driven already: the pods may be further off by now)
        double[] near = null;
        double best = in;
        double[] spot = start == null ? null : new double[]{start.x, start.y, start.heading};
        if (byWall && spot != null && !onWall(spot)) spot = null;                    // the driver says it is at the wall, whatever the page says
        for (double[] s : spot != null ? new double[][]{spot} : walls()) {
            if (Math.abs(wrap(seen - turned - s[2])) > Math.toRadians(deg)) continue;
            double c = Math.cos(s[2]), n = Math.sin(s[2]), sx = s[0] + ox * c - oy * n, sy = s[1] + ox * n + oy * c;
            double[] p = tags.robotAt(oh + s[2], tooFar);
            if (Math.hypot(p[0] - sx, p[1] - sy) > best) continue;
            best = Math.hypot(p[0] - sx, p[1] - sy);
            near = new double[]{s[0], s[1], s[2], sx, sy};
        }
        if (near == null && pictures < LL_ALONE) {
            doubt = "it stands somewhere else than the start spot? The camera looks again";
            return false;
        }
        again();
        boolean wall = near != null && atInit && onWall(near) && Math.abs(wrap(seen - turned - near[2])) <= Math.toRadians(LL_START_DEG);
        if (wall && !taught) learn(tags, oh, near, seen, up, sag);
        else if (sag) {
            return notUsed("the tags look higher or lower than before: did the camera move in its mount? INIT with the back on the wall sets it again");
        }
        double cam = seen - turned;
        if (near == null) {
            double[] p = tags.robotAt(cam + oh, tooFar);
            if (byWall) return notUsed("the robot stands at the wall, the camera says x " + Math.round(p[0]) + ", y " + Math.round(p[1]) + ": check its mount");
            if (outside(p[0], p[1], cam + oh)) return notUsed("it would stand outside the field");
            says = new double[]{p[0], p[1], wrap(cam + oh)};
            elsewhere = true;
            if (start != null) {
                moved = Math.hypot(p[0] - start.fieldX(ox, oy), p[1] - start.fieldY(ox, oy));
                movedDeg = Math.toDegrees(wrap(cam - start.heading));
            }
            if (onlyNear) return false;
            doubt = notFirst = null;
            turnTo(cam);
            put(p, ox, oy);
            return true;
        }
        elsewhere = false;
        doubt = notFirst = null;
        facing = start != null ? 0 : near[1] > 0 ? 1 : -1;
        turnTo(Math.abs(wrap(cam - near[2])) <= Math.toRadians(LL_START_DEG) ? near[2] : cam);
        double[] p = tags.robotAt(oh + rot, tooFar);
        moved = Math.hypot(p[0] - near[3], p[1] - near[4]);
        movedDeg = Math.toDegrees(wrap(rot - near[2]));
        put(p, ox, oy);
        return true;
    }

    private boolean notUsed(String why) {
        doubt = notFirst = why;
        unsure++;
        return false;
    }

    /** The robot stands at INIT where its back is on the wall: what is the camera's error? Once per INIT. */
    private void learn(HiveTags tags, double oh, double[] near, double seen, double up, boolean sag) {
        double[] p = tags.robotAt(oh + near[2], 0), m = tags.middle();
        double dx = m[0] - p[0], reads = (near[3] - p[0]) * Math.hypot(dx, m[1] - p[1]) / dx, more = reads - tooFar;
        boolean anew = sag || byWall;
        if (!anew && more < -LL_AT_WALL_IN) return;          // it stands off the wall: the camera's word counts
        if (anew || !learned) {
            tooFar = reads;
            turned = wrap(seen - near[2]);
            high = up;
        } else {
            tooFar += more > 0 ? more : 0.1 * more;          // it can't stand in the wall, but easily a little off it
            turned += 0.2 * wrap(seen - near[2] - turned);
            high += 0.2 * (up - high);
        }
        tooFar = Math.max(-LL_TOO_FAR_IN, Math.min(LL_TOO_FAR_IN, tooFar));
        learned = toSave = taught = true;
        byWall = false;
    }

    /** The four places with the back on the wall, facing a hive: {x, y, heading}. */
    private static double[][] walls() {
        double x = SimShotDatabase.RED_INIT_X, y = SimShotDatabase.RED_INIT_Y;
        return new double[][]{{x, y, Math.PI}, {x, -y, Math.PI}, {-x, y, 0}, {-x, -y, 0}};
    }

    private static boolean onWall(double[] s) {
        return Math.abs(Math.abs(s[0]) - SimShotDatabase.RED_INIT_X) < 1.5 && Math.abs(Math.sin(s[2])) < 0.05 && s[0] * Math.cos(s[2]) < 0;
    }

    private void turnTo(double rot) {
        this.rot = rot;
        headings = 0;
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
    /** The last sure picture was this far off (in). */
    public double getOff() { return off; }
    /** The hive the robot faces from its INIT spot at the wall: -1 red, +1 blue, 0 not known. */
    public int getFacing() { return facing; }
    /** The tags put it somewhere else than the start spot: {x, y, heading}, or null. */
    public double[] getElsewhere() { return elsewhere ? says : null; }
    /** The camera moved the start by this much from the start spot: {in, deg}. */
    public double[] getMoved() { return new double[]{moved, movedDeg}; }
    /** The last pictures say it stands somewhere else altogether (not believed yet: LL_AGAIN). */
    public boolean isApart() { return apart > 0; }
    /** Why the last picture didn't count, null = it did. */
    public String getDoubt() { return doubt; }
    /** So many pictures didn't count. */
    public int getUnsure() { return unsure; }

    /** For the Driver Station. */
    public String describe() {
        return onField ? String.format(Locale.US, "on the field, last %.1f in off, %d fixes | %s", off, fixes, describeError())
                : elsewhere ? String.format(Locale.US, "NOT USED: it sees the robot at x %.0f, y %.0f, %.0f deg", says[0], says[1], Math.toDegrees(says[2]))
                : "looks for the hive's tags";
    }

    // ------------------------------------------------------------------ the camera's own error, for its file (CameraStore)

    /** {too far (in), turned (rad), too high (in)} if it was learned since the last call, else null. */
    public static double[] takeLearned() {
        if (!toSave) return null;
        toSave = false;
        return new double[]{tooFar, turned, high};
    }

    public static void setLearned(double tooFarIn, double turnedRad, double highIn) {
        tooFar = tooFarIn;
        turned = turnedRad;
        high = highIn;
        learned = true;
        toSave = false;
    }

    public static String describeError() {
        return String.format(Locale.US, "reads %+.1f in, %+.1f deg%s", tooFar, Math.toDegrees(turned), learned ? "" : " (not set by a wall yet)");
    }

    static void forgetLearned() {
        tooFar = LL_READS_FAR_IN;
        turned = 0;
        high = LL_READS_HIGH_IN;
        learned = toSave = false;
    }
    static double getTooFar() { return tooFar; }

    private static double wrap(double a) { return Math.IEEEremainder(a, 2 * Math.PI); }
}
