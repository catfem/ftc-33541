package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The AprilTags under the hive cells, and where the robot is when it sees some of them (23 Dec 2026).
 *
 * Every cell has four tags (36h11, 3.25 in) on the outside of its floor. They move when the hive tips, but only between two
 * places: the cell is up or down. Up they are 14 in higher than down, so one look at the height says which it is, and with that
 * the tag's place on the field is known. A hive that is just tipping fits neither and is left out.
 *
 *   30-33 red cell away from the audience    34-37 red cell at the audience
 *   42-45 blue cell away from the audience   38-41 blue cell at the audience
 *
 * From the Competition Manual: pivot 43.95 in up, the hive 42.91 in long, tilted 30 degrees (figures 9-8 to 9-10), the tags' middle line
 * 9.938 - 2.75 in from the cell's front (figure 9-15), their order (figure 9-17). The SDK's tag library has the same numbers.
 * The real camera on 23 Dec: 187 pictures of 30-33, 49.4 in up (here 49.85), the robot's place steady to 0.1 in.
 *
 * Field: FTC coordinates, middle 0, +x towards the audience, +y towards blue, inches. No hardware in here.
 */
public class HiveTags {

    public static final int FIRST = 30, LAST = 45;
    private static final double[] ALONG_IN = {-6.5, -2.75, 2.75, 6.5};
    /** The hive level: the tags are this far out from the pivot, and this far below it. */
    private static final double OUT_IN = 42.91 / 2 - (9.938 - 2.75), BELOW_IN = 1.42, PIVOT_IN = 43.95;
    static final double TILT = Math.toRadians(30);

    public static boolean isHive(int id) { return id >= FIRST && id <= LAST; }
    /** At the audience's end of its hive (+x). */
    static boolean isAudience(int id) { return id >= 34 && id <= 41; }

    /** A tag's place on the field {x, y, up} with its cell up (raised) or down. */
    public static double[] place(int id, boolean raised) { return place(id, raised ? TILT : -TILT); }

    /** ... with its cell tilted up by this angle (rad). */
    static double[] place(int id, double tilt) {
        double side = isAudience(id) ? 1 : -1, hive = id < 38 ? SimShotDatabase.RED_INIT_Y : -SimShotDatabase.RED_INIT_Y;
        return new double[]{side * (OUT_IN * Math.cos(tilt) + BELOW_IN * Math.sin(tilt)), hive + side * ALONG_IN[(id - FIRST) % 4],
                PIVOT_IN + OUT_IN * Math.sin(tilt) - BELOW_IN * Math.cos(tilt)};
    }

    // ------------------------------------------------------------------ one picture

    private static final int MOST = LAST - FIRST + 1;
    private final int[] ids = new int[MOST];
    private final double[] forward = new double[MOST], left = new double[MOST], up = new double[MOST], tall = new double[MOST], x = new double[MOST], y = new double[MOST];
    private int seen = 0, used = 0;
    private double heading = Double.NaN, heightOff = 0, fit = 0;
    private String state = "";
    private int redUp = 0, blueUp = 0;

    /** A new picture. */
    public void clear() { seen = used = redUp = blueUp = 0; }

    /** A tag, from the robot's turning point on the floor (in): ahead, left, up. Anything but a hive's tag is left out. */
    public void add(int id, double forward, double left, double up) {
        if (!isHive(id) || seen >= MOST || Double.isNaN(forward + left + up) || forward == 0 && left == 0 && up == 0) return;
        ids[seen] = id;
        this.forward[seen] = forward;
        this.left[seen] = left;
        this.up[seen++] = up;
    }

    /** Which cells are up, and so where the tags are. @return how many can be used */
    public int solve() {
        used = 0;
        heading = Double.NaN;
        heightOff = fit = 0;
        StringBuilder s = new StringBuilder();
        for (int first = FIRST; first <= LAST; first += 4) {
            double sum = 0;
            int n = 0;
            for (int i = 0; i < seen; i++) if (ids[i] >= first && ids[i] < first + 4) { sum += up[i]; n++; }
            if (n == 0) continue;
            double high = sum / n - place(first, true)[2], low = sum / n - place(first, false)[2];
            boolean raised = Math.abs(high) < Math.abs(low);
            double off = raised ? high : low, z = place(first, raised)[2];
            boolean ok = Math.abs(off) <= LL_HEIGHT_IN;
            s.append(s.length() == 0 ? "" : ", ").append(first < 38 ? "red " : "blue ").append(isAudience(first) ? "audience cell " : "far cell ")
                    .append(ok ? raised ? "UP" : "down" : "tipping?");
            if (!ok) continue;
            int cellUp = raised == isAudience(first) ? 1 : -1;
            if (first < 38) redUp += cellUp;
            else blueUp += cellUp;
            for (int i = 0; i < seen; i++) if (ids[i] >= first && ids[i] < first + 4) {
                double[] p = place(ids[i], raised);
                keep(i, p);
                tall[used - 1] = up[used - 1] - z;
            }
        }
        state = s.toString();
        if (used > 0) fit();
        return used;
    }

    /**
     * ONE TAG THAT SAYS SOMETHING ELSE THAN THE OTHERS DOESN'T COUNT (24 Dec 2026). A flat tag fits two poses, and the camera may take the
     * wrong one for a while: then this tag looks too near or too far, and pulls the robot's place along. The four tags lie on one line: the one that
     * three others do without is left out. What is left and still isn't a line (or only two tags) is compared with the gyro: facing this way (rad;
     * NaN = not known yet) every tag says where the robot is, and one LL_TAG_OFF_IN or more from the others is left out. Never as many as stay.
     * @return false = the tags don't agree, and it can't be said which one is wrong
     */
    public boolean leaveOut(double heading) {
        int may = (used - 1) / 2;
        if (used == 4 && fit > LL_TAG_LINE_IN) {
            int worst = 0;
            double best = 1e9;
            for (int i = 0; i < used; i++) {
                double f = fitWithout(i)[1];
                if (f < best) { best = f; worst = i; }
            }
            if (best < fit / 3) { drop(worst); may--; }
        }
        if (used < 2 || used > 2 && fit <= LL_TAG_LINE_IN) return true;
        if (Double.isNaN(heading)) return used != 3;             // (two tell no heading, and the start needs one)
        while (true) {
            double c = Math.cos(heading), s = Math.sin(heading), mx = 0, my = 0, most = 0;
            int worst = 0;
            for (int i = 0; i < used; i++) {
                mx += (x[i] - forward[i] * c + left[i] * s) / used;
                my += (y[i] - forward[i] * s - left[i] * c) / used;
            }
            for (int i = 0; i < used; i++) {
                double off = Math.hypot(x[i] - forward[i] * c + left[i] * s - mx, y[i] - forward[i] * s - left[i] * c - my) * used / (used - 1);
                if (off > most) { most = off; worst = i; }
            }
            if (most <= LL_TAG_OFF_IN) return true;
            if (may-- <= 0) return false;
            drop(worst);
        }
    }

    private void drop(int i) {
        used--;
        for (int k = i; k < used; k++) {
            ids[k] = ids[k + 1]; forward[k] = forward[k + 1]; left[k] = left[k + 1]; up[k] = up[k + 1]; tall[k] = tall[k + 1]; x[k] = x[k + 1]; y[k] = y[k + 1];
        }
        fit();
    }

    /** The tags that can be used move to the front of the lists. */
    private void keep(int i, double[] p) {
        int id = ids[i];
        double f = forward[i], l = left[i], u = up[i];
        for (int k = i; k > used; k--) {
            ids[k] = ids[k - 1]; forward[k] = forward[k - 1]; left[k] = left[k - 1]; up[k] = up[k - 1]; tall[k] = tall[k - 1]; x[k] = x[k - 1]; y[k] = y[k - 1];
        }
        ids[used] = id; forward[used] = f; left[used] = l; up[used] = u;
        x[used] = p[0];
        y[used++] = p[1];
    }

    /**
     * The heading that lays the tags as seen onto the tags as they are, and how well they fit then. The heading is weak (4 tags, 13 in wide):
     * the real camera's wandered 10 deg within 15 s while the robot stood still.
     */
    private void fit() {
        double[] f = fitWithout(-1);
        heading = f[0];
        fit = f[1];
        heightOff = 0;
        for (int i = 0; i < used; i++) heightOff += tall[i] / used;
    }

    /** ... with one tag left out (-1: none): {heading (NaN: too few tags), how well they fit (in)}. */
    private double[] fitWithout(int out) {
        double mf = 0, ml = 0, mx = 0, my = 0, a = 0, b = 0, wide = 0, fit = 0;
        int n = out < 0 ? used : used - 1;
        for (int i = 0; i < used; i++) if (i != out) { mf += forward[i] / n; ml += left[i] / n; mx += x[i] / n; my += y[i] / n; }
        for (int i = 0; i < used; i++) if (i != out) {
            double f = forward[i] - mf, l = left[i] - ml, dx = x[i] - mx, dy = y[i] - my;
            a += f * dx + l * dy;
            b += f * dy - l * dx;
            wide = Math.max(wide, Math.hypot(dx, dy));
        }
        double h = Math.atan2(b, a), c = Math.cos(h), s = Math.sin(h);
        for (int i = 0; i < used; i++) if (i != out) {
            double f = forward[i] - mf, l = left[i] - ml, ex = x[i] - mx - f * c + l * s, ey = y[i] - my - f * s - l * c;
            fit += (ex * ex + ey * ey) / n;
        }
        return new double[]{n >= 3 && wide >= 4 ? h : Double.NaN, Math.sqrt(fit)};
    }

    /** How far the tags as seen are from the pattern they have on the hive (in, about its middle). The real camera: 0.18 to 0.43. */
    public double getFit() { return fit; }

    /** The robot's heading on the field from this picture alone (rad), NaN = too few tags. */
    public double getHeading() { return heading; }

    /** Where the robot is {x, y} if it faces this way; the camera reads distances this much (in) too far. */
    public double[] robotAt(double heading, double tooFar) {
        double c = Math.cos(heading), s = Math.sin(heading), rx = 0, ry = 0;
        for (int i = 0; i < used; i++) {
            double far = Math.hypot(forward[i], left[i]), k = far > 1 ? (far - tooFar) / far : 1, f = k * forward[i], l = k * left[i];
            rx += (x[i] - f * c + l * s) / used;
            ry += (y[i] - f * s - l * c) / used;
        }
        return new double[]{rx, ry};
    }

    /** The middle of the tags used, on the field {x, y}. */
    public double[] middle() {
        double mx = 0, my = 0;
        for (int i = 0; i < used; i++) { mx += x[i] / used; my += y[i] / used; }
        return new double[]{mx, my};
    }

    public int getUsed() { return used; }
    /** ... and how many it sees at all. */
    public int getSeen() { return seen; }
    /** How much higher than they should be the tags look (in): the camera's pitch or height is not quite what its page says. */
    public double getHeightOff() { return heightOff; }
    /**
     * Which cell of this hive is up: 1 = the one at the audience, -1 = the one away from it, 0 = this picture doesn't show it. A hive is stiff:
     * one cell seen down means that the other one is up.
     */
    public int getUp(boolean blue) { return Math.max(-1, Math.min(1, blue ? blueUp : redUp)); }

    /** Which cells it sees, and whether they are up. */
    public String describe() { return state; }
}
