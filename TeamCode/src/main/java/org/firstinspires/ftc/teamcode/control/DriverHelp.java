package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * HELPS THE DRIVER, DRIVES NOTHING BY ITSELF (team, 26 Dec 2026: "wall help, and hive leg help ... soft limit on walls, so it don't bang on it, but
 * it still kept the control and flexibility for driver"). It only changes what the sticks ask for, and only next to something:
 *
 *  - SOFT WALLS: the nearer a wall, a side of the hives' frame or a flower, the slower the robot may go INTO it, so that it can still brake to
 *    HELP_TOUCH_IPS before it touches. Along it and away from it nothing changes, and what the push into the wall doesn't need goes into the way along
 *    it. Touching and pushing still work. In 188 minutes of driving (24-26 Dec) the robot came to a wall 1203 times, half of them faster than 27 in/s.
 *  - LEG HELP: the stick would catch the end of the frame (by at most HELP_LEG_IN) or a flower (HELP_FLOWER_IN): the way is bent by at most HELP_LEG_DEG, so
 *    that it goes past, as fast as before. Straight at it is the driver's wish: soft like a wall.
 *  - WALL HELP: loading next to a wall, the robot turns flat to it if it is nearly flat already (HELP_SQUARE_DEG). The right stick has the last word:
 *    turned by hand it stays that way, unless that was within HELP_HAND_DEG of flat.
 *
 * THE POSITION CAN BE WRONG, so nothing here ever stops the robot: into a "wall" it still goes HELP_TOUCH_IPS, and if it gets HELP_THROUGH_IN further than
 * the wall lets it, there is none: that one is left out until the robot was away from it. No position: no help, the sticks as before.
 *
 * Field frame: inches, middle 0, + = left. No hardware in here: the PC tests run it.
 */
public class DriverHelp {

    private static final double HALF = FIELD_SIZE_IN / 2;
    /** Speed (in/s) full power will soon add: what the stick wants counts too, not only where the robot rolls. */
    private static final double STICK_IPS = 15;
    private static final double AWAY_IN = 12;
    /** Going past something on one side it goes on there, unless the other side is this much shorter (in). */
    private static final double SAME_SIDE_IN = 4;

    private final double[] through = new double[4 + PathPlan.things().length];
    private final boolean[] notThere = new boolean[through.length];
    private boolean byHand = false, soft = false, bent = false, square = false;
    private int pastWhat = -1, pastSide = 0;                 // what it goes past, on its left (+1) or right (-1)

    // the robot on the field now
    private double x, y, h, front, hx, hy;                   // hx, hy: half of its extent along the field's x and y
    private double mx, my;                                   // its middle (the turning point isn't)

    private void place(double x, double y, double h, boolean armsDown) {
        this.x = x;
        this.y = y;
        this.h = h;
        front = armsDown ? ROBOT_FRONT_ARMS_IN : ROBOT_FRONT_IN;
        double c = Math.cos(h), s = Math.sin(h), mf = (front - ROBOT_BACK_IN) / 2, ml = (ROBOT_LEFT_IN - ROBOT_RIGHT_IN) / 2;
        double hf = (front + ROBOT_BACK_IN) / 2, hl = (ROBOT_LEFT_IN + ROBOT_RIGHT_IN) / 2;
        mx = x + mf * c - ml * s;
        my = y + mf * s + ml * c;
        hx = hf * Math.abs(c) + hl * Math.abs(s);
        hy = hf * Math.abs(s) + hl * Math.abs(c);
    }

    /** Inches from the robot to wall i: +x, -x, +y, -y (- = through it). */
    private double gap(int i) { return HALF - (i == 0 ? mx + hx : i == 1 ? hx - mx : i == 2 ? my + hy : hy - my); }

    // ------------------------------------------------------------------ wall help

    /**
     * Once per loop, before power().
     * @param vx, vy   the robot's speed on the field (in/s)
     * @param loading  the driver loads      @param turning  the right stick turns
     * @return what is left to turn (rad, + = left) to stand flat to the wall, NaN = nothing to do
     */
    public double turn(double x, double y, double h, double vx, double vy, boolean loading, boolean turning) {
        place(x, y, h, false);
        square = false;
        double near = Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) if (!notThere[i]) near = Math.min(near, gap(i) - HELP_SQUARE_S * Math.max(0, into(i, vx, vy)));
        if (!HELP_SQUARE || !loading || near > HELP_SQUARE_IN) {
            byHand = false;
            return Double.NaN;
        }
        if (turning) byHand = true;
        double off = PathPlan.wrap(Math.round(h / (Math.PI / 2)) * (Math.PI / 2) - h);
        if (turning || Math.abs(off) > Math.toRadians(byHand ? HELP_HAND_DEG : HELP_SQUARE_DEG)) return Double.NaN;
        square = true;
        return off;
    }

    private static double into(int i, double vx, double vy) { return i == 0 ? vx : i == 1 ? -vx : i == 2 ? vy : -vy; }

    // ------------------------------------------------------------------ soft walls and leg help

    /**
     * @param x, y, h        the robot on the field       @param vx, vy  its speed there (in/s)      @param w  its turn rate (rad/s)
     * @param forward, left  the power the driver asks for (robot frame)      @param volts  the battery
     * @param armsDown       the flower arms are down: then it wants to be at a flower
     * @return {forward, left}: the same, softer
     */
    public double[] power(double dt, double x, double y, double h, double vx, double vy, double w, double forward, double left, double volts, boolean armsDown) {
        soft = bent = false;
        double c = Math.cos(h), s = Math.sin(h), most = Math.max(1, Math.abs(forward) + Math.abs(left));
        double[] p = {forward * c - left * s, forward * s + left * c};
        double[][] things = PathPlan.things();
        place(x, y, h, armsDown);
        if (HELP_LEGS && Math.hypot(p[0], p[1]) >= HELP_LEG_STICK) bend(p, vx, vy, things, armsDown);
        if (HELP_WALLS) {
            // turning swings the corners out: the bigger robot of now and of a moment later
            double nowX = hx, nowY = hy, nowMx = mx, nowMy = my;
            place(x, y, h + w * 0.1, armsDown);
            double[] v = {vx, vy};
            for (int i = 0; i < 4; i++) {
                double later = gap(i), sign = i % 2 == 0 ? 1 : -1;
                double now = HALF - (i < 2 ? sign * nowMx + nowX : sign * nowMy + nowY);
                limit(i, dt, Math.min(now, later), i < 2 ? sign : 0, i < 2 ? 0 : sign, v, p, most, volts);
            }
            place(x, y, h, armsDown);
            for (int k = 0; k < things.length; k++) {
                if (k >= 2 && armsDown) continue;
                double[] hit = sweep(things[k], 0, vx + STICK_IPS * p[0], vy + STICK_IPS * p[1]);
                if (hit != null) limit(4 + k, dt, hit[1], hit[2], hit[3], v, p, most, volts);
                else if (sweepGap(things[k]) > AWAY_IN) { notThere[4 + k] = false; through[4 + k] = 0; }
            }
        }
        double f = p[0] * c + p[1] * s, l = -p[0] * s + p[1] * c;
        return new double[]{f, l};
    }

    /** Power p (field) goes into this thing, gap inches away in the direction nx, ny: at most what still lets the robot brake. */
    private void limit(int i, double dt, double gap, double nx, double ny, double[] v, double[] p, double most, double volts) {
        double in = v[0] * nx + v[1] * ny, wants = (p[0] * nx + p[1] * ny) / most;
        if (gap > AWAY_IN) {
            notThere[i] = false;
            through[i] = 0;
        } else if (gap < 0.5 && in > 4) {
            through[i] += in * dt;
            if (through[i] > HELP_THROUGH_IN) notThere[i] = true;
        } else if (in < 1) {
            through[i] = 0;                                  // it holds: there it is
        }
        if (notThere[i] || in <= 0 && wants <= 0) return;
        double room = gap - HELP_EARLY_IN - Math.max(0, in) * HELP_DELAY_S;
        double fastest = Math.sqrt(HELP_TOUCH_IPS * HELP_TOUCH_IPS + 2 * HELP_BRAKE_IPS2 * Math.max(0, room));
        double may = 12 / Math.max(8, volts) * (fastest / ODO_PREDICT_FORWARD_IPS + HELP_GAIN * (fastest - in));
        may = Math.max(-1, may);
        if (wants <= may) return;
        soft = true;
        double alongX = p[0] - wants * most * nx, alongY = p[1] - wants * most * ny, k = 1;
        if (may < 0) {                                       // braking comes first: the wheels share |forward| + |left| <= 1
            double cost = Math.abs(Math.cos(h - Math.atan2(ny, nx))) + Math.abs(Math.sin(h - Math.atan2(ny, nx)));
            k = Math.min(1, Math.max(0, 1 / cost + may) / Math.max(1e-6, Math.hypot(alongX, alongY)));
        }
        p[0] = k * alongX + may * nx;
        p[1] = k * alongY + may * ny;
    }

    /** The way left (in) once the wheels do what they are told. */
    private static double room(double way, double speed) { return Math.max(1, way - 0.1 * Math.max(0, speed)); }

    /** The way p (field) would only just catch something: bent, so that it goes past. */
    private void bend(double[] p, double vx, double vy, double[][] things, boolean armsDown) {
        double size = Math.hypot(p[0], p[1]), dx = p[0] / size, dy = p[1] / size, needs = 0;
        double first = HELP_LEG_AHEAD_IN + HELP_LEG_S * Math.max(0, vx * dx + vy * dy);     // so far ahead it looks
        int what = -1;
        for (int k = 0; k < things.length; k++) {
            if (k >= 2 && armsDown || notThere[4 + k]) continue;
            double[] hit = sweep(things[k], HELP_LEG_CLEAR_IN, dx, dy);
            if (hit == null || hit[0] > first) continue;
            if (hit[0] <= 0 && sweep(things[k], 0, dx, dy) == null) continue;                     // close beside it already: it goes past
            // across the way: how far to the left, or to the right, until it is past
            double c = Math.cos(h), s = Math.sin(h), a = Math.abs(-dy * c + dx * s), b = Math.abs(dy * s + dx * c);
            double me = (front + ROBOT_BACK_IN) / 2 * a + (ROBOT_LEFT_IN + ROBOT_RIGHT_IN) / 2 * b;
            double it = things[k][2] * Math.abs(dy) + things[k][3] * Math.abs(dx) + HELP_LEG_CLEAR_IN;
            double off = -(things[k][0] - mx) * dy + (things[k][1] - my) * dx;                 // it is this far to the left
            double toLeft = off + it + me, toRight = me + it - off, need = toLeft - (k == pastWhat ? pastSide * SAME_SIDE_IN : 0) < toRight ? toLeft : -toRight;
            if (Math.abs(need) > (k < 2 ? HELP_LEG_IN : HELP_FLOWER_IN) + HELP_LEG_CLEAR_IN + (k == pastWhat ? SAME_SIDE_IN : 0)) continue;
            if (k != pastWhat && Math.atan2(Math.abs(need), room(hit[0], vx * dx + vy * dy)) < Math.toRadians(HELP_LEG_FROM_DEG)) continue;    // time enough: the driver may steer
            first = hit[0];
            needs = need;
            what = k;
        }
        pastWhat = what;
        pastSide = needs > 0 ? 1 : -1;
        if (what < 0) return;
        bent = true;
        double aside = (vy * dx - vx * dy) * HELP_LEG_ROLL_S;      // it rolls on sideways so far by itself
        needs = needs > 0 ? Math.max(0, needs - Math.max(0, aside)) : Math.min(0, needs - Math.min(0, aside));
        double most = Math.toRadians(HELP_LEG_DEG);
        double by = Math.max(-most, Math.min(most, Math.atan2(needs, room(first, vx * dx + vy * dy)))), c = Math.cos(by), s = Math.sin(by);
        p[0] = size * (dx * c - dy * s);
        p[1] = size * (dx * s + dy * c);
    }

    /**
     * The robot goes on like this (vx, vy) without turning: does it meet this box (more inches bigger all around)?
     * @return {how long until then, gap (in) in the direction it meets it, that direction x, y}, null = it goes past
     */
    private double[] sweep(double[] t, double more, double vx, double vy) {
        double c = Math.cos(h), s = Math.sin(h), ac = Math.abs(c), as = Math.abs(s), bx = t[2] + more, by = t[3] + more;
        double hf = (front + ROBOT_BACK_IN) / 2, hl = (ROBOT_LEFT_IN + ROBOT_RIGHT_IN) / 2, dx = t[0] - mx, dy = t[1] - my;
        double enter = Double.NEGATIVE_INFINITY, leave = Double.POSITIVE_INFINITY, gap = Double.NEGATIVE_INFINITY, nx = 0, ny = 0, deep = Double.NEGATIVE_INFINITY, deepX = 0, deepY = 0;
        for (int k = 0; k < 4; k++) {
            double ax = k == 0 ? 1 : k == 1 ? 0 : k == 2 ? c : -s, ay = k == 0 ? 0 : k == 1 ? 1 : k == 2 ? s : c;
            double d = dx * ax + dy * ay, v = vx * ax + vy * ay;
            double r = k == 0 ? hx + bx : k == 1 ? hy + by : k == 2 ? hf + bx * ac + by * as : hl + bx * as + by * ac;
            double side = d >= 0 ? 1 : -1, g = Math.abs(d) - r;
            if (g > deep) { deep = g; deepX = side * ax; deepY = side * ay; }
            if (Math.abs(v) < 1e-9) {
                if (g > 0) return null;
                continue;
            }
            double in = (d - Math.copySign(r, v)) / v, out = (d + Math.copySign(r, v)) / v;
            if (in > enter) { enter = in; gap = g; nx = side * ax; ny = side * ay; }
            leave = Math.min(leave, out);
        }
        if (enter > leave || leave < 0) return null;
        if (deep <= 0) return new double[]{0, deep, deepX, deepY};   // it touches it already: out the nearest way
        return enter < 0 ? null : new double[]{enter, gap, nx, ny};
    }

    private double sweepGap(double[] t) { return Math.max(Math.abs(t[0] - mx) - hx - t[2], Math.abs(t[1] - my) - hy - t[3]); }

    /** For the Driver Station and the log, "" = the sticks alone. */
    public String describe() {
        return bent ? soft ? "past the leg, soft" : "past the leg" : square ? soft ? "flat to the wall, soft" : "flat to the wall" : soft ? "soft wall" : "";
    }

    public boolean isSoft() { return soft; }
    public boolean isBent() { return bent; }
}
