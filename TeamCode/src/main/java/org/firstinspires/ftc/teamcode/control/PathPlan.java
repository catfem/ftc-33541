package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import org.firstinspires.ftc.teamcode.subsystems.ShotZone;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * A path drawn on the field web page, ready to be driven (team, 22 Dec 2026: "use Pedro Pathing as example"). The ideas are
 * Pedro's: Bezier curves, a heading that belongs to the place on the path and not to the clock, and braking worked
 * out from what the robot can really do. The code is ours, no library.
 *
 * As text (what the page sends and the hub saves):  speed[s];x,y,heading,mode[i][s][,cx,cy[,cx,cy]];...
 *  - speed: percent of the fastest the robot can drive the path (20-100).
 *  - every point after that: field inches and degrees (whole numbers), how the robot points on the way there, and 0-2
 *    points that bend the way (a line, a quadratic, a cubic Bezier curve).
 *  - mode: h = turns evenly to the point's heading, f = front first, b = back first (then the point's heading is not used).
 *  - events (team, 22 Dec): i = intake and supply on, on the way to this point; s = it stops there and shoots a burst.
 *    s after the speed: a burst at the INIT spot, before it drives. PathEvents runs them.
 * The path starts at the INIT spot of the page (FieldStart): one place for both, so they can't disagree.
 *
 * Built once into a table of places a fraction of an inch apart: where, which way, which heading, how fast at most.
 * No hardware in here: the PC tests run it. Inches, seconds, radians, field frame.
 */
public final class PathPlan {

    public static final int MAX_POINTS = 20;
    private static final double STEP_IN = 0.4;
    /** Front / back first: this many inches to turn into the path's direction, per radian. */
    private static final double TURN_IN_PER_RAD = 10;

    /** The table: distance driven, place, target heading (not wrapped), fastest speed there, heading change per inch. */
    final double[] s, x, y, h, v, hRate;
    /** Way from this place to the next one (field direction). */
    final double[] ux, uy;
    /** A corner sharper than CORNER_RAD here: the robot must get there before it goes on. */
    final boolean[] corner;
    /** Intake and supply on, from this place to the next one. */
    final boolean[] intake;
    /** The places where it stops and shoots, in order (0 = the INIT spot). */
    final int[] shots;
    /** Planned seconds from START until it gets to each place. */
    final double[] t;
    final int n;
    /** It starts on the blue side (x below 0), so it shoots at the blue hive. */
    public final boolean blue;
    /** Seconds it should take. */
    public final double seconds;
    /** What the robot would touch and where it can't score from, "" = nothing. */
    public final String warning;

    static final double CORNER_RAD = 0.5;

    private PathPlan(List<double[]> places, double speed, List<Integer> stops, boolean[] loads) {
        n = places.size();
        blue = places.get(0)[0] < 0;
        intake = loads;
        t = new double[n];
        shots = new int[stops.size()];
        for (int i = 0; i < shots.length; i++) shots[i] = stops.get(i);
        s = new double[n]; x = new double[n]; y = new double[n]; h = new double[n];
        v = new double[n]; hRate = new double[n]; ux = new double[n]; uy = new double[n];
        corner = new boolean[n];
        for (int i = 0; i < n; i++) {
            double[] p = places.get(i);
            x[i] = p[0]; y[i] = p[1]; h[i] = p[2];
            if (i > 0) s[i] = s[i - 1] + Math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
        }
        for (int i = 0; i + 1 < n; i++) {
            double d = s[i + 1] - s[i];
            ux[i] = (x[i + 1] - x[i]) / d;
            uy[i] = (y[i + 1] - y[i]) / d;
            hRate[i] = (h[i + 1] - h[i]) / d;
        }
        ux[n - 1] = ux[n - 2]; uy[n - 1] = uy[n - 2]; hRate[n - 1] = hRate[n - 2];
        limits(speed);
        seconds = time();
        String touches = touches(), misses = misses(), and = touches.isEmpty() || misses.isEmpty() ? "" : " and ";
        warning = touches + and + misses + (seconds <= AUTO_S ? "" : (touches + misses).isEmpty() ? "needs longer than the 30 s of Auto" : " and needs longer than the 30 s of Auto");
    }

    /** Auto (s); more than a burst from a flywheel that already spins: one from rest (s). */
    private static final double AUTO_S = 30, FROM_REST_S = 0.9;

    /** The robot's top speed going this way (dir = field direction - heading), turning this much per inch, at full power. */
    static double topSpeed(double dir, double turnPerIn) {
        double f = Math.abs(Math.cos(dir)), l = Math.abs(Math.sin(dir));
        double freeTurn = DRIVE_FREE_RPM * 2 * Math.PI / 60 * DRIVE_WHEEL_RADIUS_MM / DRIVE_TURN_ARM_MM;
        double perIps = f / ODO_PREDICT_FORWARD_IPS + l / ODO_PREDICT_LEFT_IPS + Math.abs(turnPerIn) / freeTurn;
        double friction = f * ODO_PREDICT_FORWARD_FRICTION + l * ODO_PREDICT_LEFT_FRICTION;
        return Math.max(1, (PATH_POWER - friction) / perIps);
    }

    private void limits(double speed) {
        for (int i = 0; i < n; i++) {
            double dir = Math.atan2(uy[i], ux[i]) - h[i];
            v[i] = speed * Math.min(topSpeed(dir, hRate[i]), PATH_TURN_MAX / Math.max(1e-6, Math.abs(hRate[i])));
            if (i > 0) {
                v[i] = Math.min(v[i], speed * topSpeed(Math.atan2(uy[i - 1], ux[i - 1]) - h[i], hRate[i - 1]));
                double cos = Math.max(-1, Math.min(1, ux[i] * ux[i - 1] + uy[i] * uy[i - 1])), bend = Math.acos(cos);
                corner[i] = i < n - 1 && bend > CORNER_RAD;
                if (bend > 1e-4) {
                    // a curve: what the tiles hold sideways. A corner: as fast as it is cut by no more than PATH_CUT_IN
                    double curve = PATH_SIDE_IPS2 * (s[i] - s[i - 1]) / bend, half = Math.cos(bend / 2);
                    double cut = PATH_SIDE_IPS2 * PATH_CUT_IN * half / Math.max(1e-6, 1 - half);
                    v[i] = Math.min(v[i], Math.sqrt(bend > CORNER_RAD ? cut : Math.max(curve, cut)));
                }
            }
        }
        v[n - 1] = 0;
        for (int i : shots) {
            v[i] = 0;
            corner[i] = false;
        }
        for (int i = n - 2; i >= 0; i--)                                   // slow enough to brake for what comes
            v[i] = Math.min(v[i], Math.sqrt(v[i + 1] * v[i + 1] + 2 * PATH_BRAKE_IPS2 * (s[i + 1] - s[i])));
    }

    private double time() {
        double sum = 0, now = 0;
        for (int i = 0, k = 0; ; i++) {
            t[i] = sum;
            if (k < shots.length && shots[k] == i) {
                sum += PATH_SHOT_S + (i == 0 || intake[i - 1] ? FROM_REST_S : 0);
                now = 0;
                k++;
                if (i == n - 1) return sum;
            }
            if (i == n - 1) return sum + 0.3;                             // settling on the last point
            double d = s[i + 1] - s[i];
            // the faster it is, the less the motors can still speed it up
            double top = topSpeed(Math.atan2(uy[i], ux[i]) - h[i], hRate[i]);
            double gain = Math.max(5, Math.min(PATH_ACCEL_IPS2, (top - now) / ODO_PREDICT_FORWARD_LAG_S));
            double next = Math.min(v[i + 1], Math.sqrt(now * now + 2 * gain * d));
            sum += 2 * d / Math.max(2, now + next);
            now = next;
        }
    }

    public double length() { return s[n - 1]; }
    /** Bursts on the way. */
    public int bursts() { return shots.length; }
    public boolean hasIntake() { return loadsBetween(0, n - 1); }
    /** The intake runs somewhere between these two places. */
    boolean loadsBetween(int from, int to) {
        for (int i = from; i < to; i++) if (intake[i]) return true;
        return false;
    }
    /** Where burst k (0 = the first) is shot from: {x, y, heading}. */
    public double[] shotPlace(int k) { return new double[]{x[shots[k]], y[shots[k]], h[shots[k]]}; }

    private String misses() {
        for (int i : shots)
            if (!ShotZone.at(blue, x[i], y[i], h[i]).inZone) return "can't score from x " + Math.round(x[i]) + ", y " + Math.round(y[i]);
        return "";
    }

    // ------------------------------------------------------------------ what is in the way

    /** The hive's frame (two sides at x = +-24.73, 38.95 in long) and the four flowers at the walls: {x, y, half x, half y}. */
    private static final double[][] THINGS = {
            {-24.73, 0, 0.75, 19.48}, {24.73, 0, 0.75, 19.48},
            {-24, 69.25, 2.75, 2.75}, {69.25, 24, 2.75, 2.75}, {24, -69.25, 2.75, 2.75}, {-69.25, -24, 2.75, 2.75}};

    private String touches() {
        for (int i = 0; i < n; i++) {
            double c = Math.cos(h[i]), sn = Math.sin(h[i]), wall = FIELD_SIZE_IN / 2 + 0.6, more = ROBOT_SIZE_UNSURE_IN;
            for (int k = 0; k < 4; k++) {                                  // the wall: only with what surely belongs to the robot
                double a = k < 2 ? ROBOT_FRONT_IN : -ROBOT_BACK_IN, b = k % 2 == 0 ? ROBOT_LEFT_IN : -ROBOT_RIGHT_IN;
                if (Math.abs(x[i] + a * c - b * sn) > wall || Math.abs(y[i] + a * sn + b * c) > wall)
                    return at("a wall", i);
            }
            double gap = s[i] < 6 ? 0 : 1;                                 // it can drive an inch beside the path; at INIT it stands
            for (int k = 0; k < THINGS.length; k++)
                if (overlap(THINGS[k], x[i], y[i], c, sn, more, gap)) return at(k < 2 ? "the hive frame" : "a flower", i);
        }
        return "";
    }

    private String at(String what, int i) { return "comes too close to " + what + " near x " + Math.round(x[i]) + ", y " + Math.round(y[i]); }

    /** Robot (box around its turning point, more inches bigger except at its back) closer than gap to a box that isn't turned. */
    private static boolean overlap(double[] t, double x, double y, double c, double s, double more, double gap) {
        double mf = (ROBOT_FRONT_IN + more - ROBOT_BACK_IN) / 2, hf = (ROBOT_FRONT_IN + more + ROBOT_BACK_IN) / 2 + gap;
        double ml = (ROBOT_LEFT_IN - ROBOT_RIGHT_IN) / 2, hl = (ROBOT_LEFT_IN + ROBOT_RIGHT_IN) / 2 + more + gap;
        double dx = t[0] - (x + mf * c - ml * s), dy = t[1] - (y + mf * s + ml * c), ac = Math.abs(c), as = Math.abs(s);
        return Math.abs(dx) < t[2] + hf * ac + hl * as && Math.abs(dy) < t[3] + hf * as + hl * ac
                && Math.abs(dx * c + dy * s) < hf + t[2] * ac + t[3] * as
                && Math.abs(-dx * s + dy * c) < hl + t[2] * as + t[3] * ac;
    }

    // ------------------------------------------------------------------ text -> path

    /** The text is a path (whatever its start). */
    public static boolean isPath(String text) { return parse(text, 0, 0, 0) != null; }

    /** The path from this start (inches, radians), or null: not a path. */
    public static PathPlan parse(String text, double startX, double startY, double startH) {
        if (text == null || text.length() > 1200) return null;
        String[] parts = text.split(";", -1);
        if (parts.length < 2 || parts.length > MAX_POINTS + 1) return null;
        List<double[]> places = new ArrayList<>();
        List<Integer> shots = new ArrayList<>(), loads = new ArrayList<>();      // loads: first and last place, first and last ...
        places.add(new double[]{startX, startY, startH});
        try {
            boolean first = parts[0].endsWith("s");
            int speed = Integer.parseInt(first ? parts[0].substring(0, parts[0].length() - 1) : parts[0]);
            if (speed < 20 || speed > 100) return null;
            if (first) shots.add(0);
            for (int k = 1; k < parts.length; k++) {
                String[] f = parts[k].split(",", -1);
                if (f.length != 4 && f.length != 6 && f.length != 8 || !f[3].matches("[hfb]i?s?")) return null;
                double[] from = places.get(places.size() - 1);
                double[] px = new double[f.length / 2], py = new double[f.length / 2];       // start, bends, end
                px[0] = from[0];
                py[0] = from[1];
                int last = px.length - 1;
                px[last] = inches(f[0]);
                py[last] = inches(f[1]);
                for (int c = 1; c < last; c++) {
                    px[c] = inches(f[2 + 2 * c]);
                    py[c] = inches(f[3 + 2 * c]);
                }
                int deg = Integer.parseInt(f[2]);
                if (deg < 0 || deg >= 360) return null;
                int before = places.size() - 1;
                add(places, px, py, f[3].charAt(0), Math.toRadians(deg), from[2]);
                int now = places.size() - 1;
                if (f[3].indexOf('i') > 0) {
                    loads.add(before);
                    loads.add(now);
                }
                if (f[3].indexOf('s') > 0 && !shots.contains(now)) shots.add(now);
            }
            if (places.size() < 3) return null;
            boolean[] intake = new boolean[places.size()];
            for (int k = 0; k < loads.size(); k += 2) Arrays.fill(intake, loads.get(k), loads.get(k + 1), true);
            return new PathPlan(places, speed / 100.0, shots, intake);
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static double inches(String text) {
        int in = Integer.parseInt(text);
        if (Math.abs(in) > 72) throw new NumberFormatException();
        return in;
    }

    /** One Bezier curve, its first place is there already. */
    private static void add(List<double[]> places, double[] px, double[] py, char mode, double heading, double from) {
        double way = 0;
        for (int i = 1; i < px.length; i++) way += Math.hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
        if (way < 0.5) return;                                             // the same place twice
        int first = places.size(), count = (int) Math.ceil(way / STEP_IN);
        double lastX = px[0], lastY = py[0], total = 0;
        List<Double> dist = new ArrayList<>(), dir = new ArrayList<>();
        for (int i = 1; i <= count; i++) {
            double[] p = bezier(px, py, (double) i / count);
            double d = Math.hypot(p[0] - lastX, p[1] - lastY);
            if (d < 0.02 && i < count || d < 1e-6) continue;               // too close to have a direction
            total += d;
            dist.add(total);
            dir.add(Math.atan2(p[1] - lastY, p[0] - lastX));
            places.add(new double[]{p[0], p[1], 0});
            lastX = p[0];
            lastY = p[1];
        }
        if (mode == 'h') {
            double turn = wrap(heading - from);
            for (int i = 0; i < dist.size(); i++) places.get(first + i)[2] = from + turn * dist.get(i) / total;
            return;
        }
        // front / back first: the path's direction, reached in the first inches
        double back = mode == 'b' ? Math.PI : 0, off = wrap(from - dir.get(0) - back), before = from - off;
        double blend = Math.min(total, Math.abs(off) * TURN_IN_PER_RAD);
        for (int i = 0; i < dist.size(); i++) {
            before += wrap(dir.get(i) + back - before);
            places.get(first + i)[2] = before + (dist.get(i) < blend ? off * (1 - dist.get(i) / blend) : 0);
        }
    }

    private static double[] bezier(double[] px, double[] py, double t) {
        double[] a = px.clone(), b = py.clone();
        for (int k = a.length - 1; k > 0; k--)
            for (int i = 0; i < k; i++) {
                a[i] += (a[i + 1] - a[i]) * t;
                b[i] += (b[i + 1] - b[i]) * t;
            }
        return new double[]{a[0], b[0]};
    }

    static double wrap(double a) { return Math.IEEEremainder(a, 2 * Math.PI); }
}
