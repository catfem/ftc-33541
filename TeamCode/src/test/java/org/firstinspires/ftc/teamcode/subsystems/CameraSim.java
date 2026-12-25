package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Arrays;
import java.util.Locale;
import java.util.Random;

/**
 * The robot drives about the field, its pods count a little wrong, and the camera sees the hive's tags now and then: does HiveTags +
 * FieldFix know the distance and the direction to the hive? Like the real camera on 23 Dec 2026 (187 pictures, standing):
 *  - it reads 1.0 in too far and 1.2 in too low from the wall (25 Dec; 23 Dec 2.4 and 0.7): pitch 1.4 deg off does that;
 *  - each picture's place is good to 0.15 in, its HEADING is not: it wandered from -7 to +3.6 deg within 15 s, each value for seconds
 *    (the tags' distances wander against each other, WANDER_IN), so averaging doesn't help.
 * The rest is assumed: those errors differ a little from robot to robot, the camera is turned by 1 deg, the pods count 2 % too far, 1 in a slip,
 * the gyro 1 deg a minute, and now and then a picture is bad (badShare: a tag read 3 to 20 in wrong, or only one tag seen).
 *
 * main() prints the table the gains in RobotConstants were picked from.
 */
class CameraSim {

    /** Where the camera sits (in) and its view (deg), up from level. */
    private static final double LENS_AHEAD = 3.78, LENS_UP = 8.35, PITCH = 57, HALF_V = 21, HALF_H = 27.2;
    private static final double DT = 0.021, DELAY_ERROR_S = 0.006, NOISE_IN = 0.13, WANDER_IN = 0.4, WANDER_S = 3;

    /** What is wrong with this robot and this field. */
    double pitchOff, scale, yawOff, podStretch, gyroDrift, slipX, slipY;
    /** The robot at INIT, and where the code is told that it is (null = at the wall). */
    double x = 64.05, y = -12.75, h = Math.PI;
    boolean camera = true;
    /** This share of the pictures is bad. */
    double badShare = 0;
    /** It sees only one tag of every cell. */
    boolean onlyOne = false;
    /**
     * This share of the time one tag of every cell is read 2 to 12 in too near or too far, for 1.5 s: a flipped tag (two poses fit a flat
     * plate), or a corner covered by a pollen. And this share of the tags can't be seen at all, others every 0.7 s.
     */
    static double stuckShare = 0, coverShare = 0;
    private final Random faults;
    private double stuckUntil = 0, coverUntil = 0, stuckBy = 0;
    private int stuckTag = -1;
    private final boolean[] covered = new boolean[4];
    private final double[] wander = new double[HiveTags.LAST + 1];
    /** When each hive tips (s), 1.5 s long: red, blue. */
    double[] tipsAt = {1e9, 1e9};

    final HiveTags tags = new HiveTags();
    final FieldFix fix = new FieldFix();
    private final Random random;
    private double ox = 0, oy = 0, oh = 0, t = 0, vx = 0, vy = 0, w = 0;
    int seen = 0;
    boolean driven = false;

    CameraSim(long seed) {
        random = new Random(seed);
        faults = new Random(seed * 13 + 5);
        pitchOff = 1.4 + 0.4 * random.nextGaussian();
        scale = 1 + 0.005 * random.nextGaussian();
        for (int id = HiveTags.FIRST; id <= HiveTags.LAST; id++) wander[id] = WANDER_IN * random.nextGaussian();
        yawOff = random.nextGaussian();
        podStretch = 1.02 + 0.01 * random.nextGaussian();
        gyroDrift = Math.toRadians(random.nextGaussian()) / 60;
    }

    private double tilt(int id) {
        boolean red = id < 38;
        double done = Math.max(0, Math.min(1, (t - tipsAt[red ? 0 : 1]) / 1.5)), at = HiveTags.TILT * (1 - 2 * done);
        return HiveTags.isAudience(id) == red ? at : -at;                     // at the start red's audience cell and blue's far one are up
    }

    /** One loop: the robot goes on with these speeds (field, in/s and rad/s). */
    void step(double vx, double vy, double w) {
        driven |= vx != 0 || vy != 0 || w != 0;
        this.vx = vx; this.vy = vy; this.w = w;
        double c = Math.cos(h), s = Math.sin(h), f = (vx * c + vy * s) * DT * podStretch, l = (-vx * s + vy * c) * DT * podStretch;
        double co = Math.cos(oh), so = Math.sin(oh);
        ox += f * co - l * so + slipX * co - slipY * so;
        oy += f * so + l * co + slipX * so + slipY * co;
        slipX = slipY = 0;
        x += vx * DT;
        y += vy * DT;
        h += w * DT;
        oh += (w + gyroDrift) * DT;
        t += DT;
        double keep = Math.exp(-DT / WANDER_S);
        for (int id = HiveTags.FIRST; id <= HiveTags.LAST; id++) wander[id] = keep * wander[id] + WANDER_IN * Math.sqrt(1 - keep * keep) * random.nextGaussian();
        if (camera) look();
    }

    private void look() {
        if (Math.hypot(vx, vy) > RobotConstants.LL_MAX_SPEED_IPS || Math.abs(w) > RobotConstants.LL_MAX_TURN_RADPS) return;
        tags.clear();
        double late = DELAY_ERROR_S * random.nextGaussian(), rx = x - vx * late, ry = y - vy * late, rh = h - w * late;
        boolean bad = random.nextDouble() < badShare, single = bad && random.nextBoolean() || onlyOne;
        int wrongOne = random.nextInt(4), added = 0;
        if (t > stuckUntil) {
            stuckUntil = t + 1.5;
            stuckTag = faults.nextDouble() < stuckShare ? faults.nextInt(4) : -1;
            stuckBy = (faults.nextBoolean() ? 1 : -1) * (2 + 10 * faults.nextDouble());
        }
        if (t > coverUntil) {
            coverUntil = t + 0.7;
            for (int i = 0; i < 4; i++) covered[i] = faults.nextDouble() < coverShare;
        }
        double wrongBy = (random.nextBoolean() ? 1 : -1) * (3 + 17 * random.nextDouble());
        double c = Math.cos(rh), s = Math.sin(rh), p = Math.toRadians(PITCH + pitchOff), a = Math.toRadians(PITCH), yaw = Math.toRadians(yawOff);
        for (int id = HiveTags.FIRST; id <= HiveTags.LAST; id++) {
            double tilt = tilt(id), side = HiveTags.isAudience(id) ? 1 : -1, at[] = HiveTags.place(id, tilt);
            double f = (at[0] - rx) * c + (at[1] - ry) * s - LENS_AHEAD, l = -(at[0] - rx) * s + (at[1] - ry) * c, u = at[2] - LENS_UP;
            // does the tag's face look at the lens?
            double far = Math.sqrt(f * f + l * l + u * u), nx = side * Math.sin(tilt), nz = -Math.cos(tilt);
            double towards = -(nx * (f * c - l * s) + nz * u) / far;
            if (towards < 0.4 || far > 110) continue;
            // in the camera: ahead along the lens, left, up in the picture
            double fy = f * Math.cos(yaw) + l * Math.sin(yaw), ly = -f * Math.sin(yaw) + l * Math.cos(yaw);
            double z = fy * Math.cos(p) + u * Math.sin(p), v = -fy * Math.sin(p) + u * Math.cos(p);
            if (z < 5 || Math.toDegrees(Math.atan2(Math.abs(v), z)) > HALF_V || Math.toDegrees(Math.atan2(Math.abs(ly), z)) > HALF_H) continue;
            if (single && added > 0 || covered[(id - HiveTags.FIRST) % 4]) continue;
            added++;
            int first = id - (id - HiveTags.FIRST) % 4;
            double mean = (wander[first] + wander[first + 1] + wander[first + 2] + wander[first + 3]) / 4;       // together they stay
            double k = scale * (1 + Math.pow(far / 64, 2) * (NOISE_IN * random.nextGaussian() + wander[id] - mean) / far);
            if (bad && (single || (id - first) == wrongOne)) k *= 1 + wrongBy / far;
            if ((id - first) == stuckTag) k *= 1 + stuckBy / far;
            z *= k; v *= k; ly *= k;
            // and what its page's numbers make of it
            tags.add(id, z * Math.cos(a) - v * Math.sin(a) + LENS_AHEAD, ly, z * Math.sin(a) + v * Math.cos(a) + LENS_UP);
        }
        if (tags.solve() == 0) return;
        seen++;
        fix.picture(tags, ox, oy, oh, !driven);
    }

    /** To this place (field), as a driver does it; stands there for so long (s). */
    void drive(double tx, double ty, double th, double ips, double stand) {
        for (int i = 0; i < 2000; i++) {
            double dx = tx - x, dy = ty - y, d = Math.hypot(dx, dy), dh = Math.IEEEremainder(th - h, 2 * Math.PI);
            if (d < 0.3 && Math.abs(dh) < 0.01) break;
            double v = Math.min(ips, 4 * d), turn = Math.max(-3, Math.min(3, 4 * dh));
            step(d < 1e-6 ? 0 : v * dx / d, d < 1e-6 ? 0 : v * dy / d, turn);
        }
        for (double e = t + stand; t < e; ) step(0, 0, 0);
    }

    /** The robot as the code sees it: {x, y, heading} on the field (start = {x, y, heading} it is told). */
    double[] pose() {
        if (fix.isOnField()) return new double[]{fix.toX(ox, oy), fix.toY(ox, oy), oh + fix.getRot()};
        double c = Math.cos(Math.PI), s = Math.sin(Math.PI);
        return new double[]{64.05 + ox * c - oy * s, -12.75 + ox * s + oy * c, oh + Math.PI};
    }

    /** How wrong are the distance to a cell's opening (in) and the direction to it (deg). */
    double[] wrong(double cellX, double cellY) {
        double[] p = pose();
        double d = Math.hypot(cellX - p[0], cellY - p[1]) - Math.hypot(cellX - x, cellY - y);
        double a = Math.atan2(cellY - p[1], cellX - p[0]) - p[2] - Math.atan2(cellY - y, cellX - x) + h;
        return new double[]{d, Math.toDegrees(Math.IEEEremainder(a, 2 * Math.PI))};
    }

    /** A match: six trips to load and back to a shooting place. @return the errors at every shot {in, deg} */
    static double[][] match(long seed, boolean camera) {
        FieldFix.forgetLearned();
        CameraSim s = new CameraSim(seed);
        s.camera = camera;
        Random r = new Random(seed * 31 + 7);
        s.x += 0.4 * r.nextGaussian();
        s.y += 0.8 * r.nextGaussian();
        s.h += Math.toRadians(0.7 * r.nextGaussian());
        double cellX = SimShotDatabase.CELL_OFFSET_IN, cellY = SimShotDatabase.RED_INIT_Y;
        for (int i = 0; i < 40; i++) s.step(0, 0, 0);
        double[][] e = new double[6][];
        for (int k = 0; k < e.length; k++) {
            s.drive(20 + 40 * r.nextDouble(), -60 + 25 * r.nextDouble(), 6 * r.nextDouble(), 45, 0.6);
            s.slipX = r.nextGaussian();
            s.slipY = r.nextGaussian();
            double far = 32 + 20 * r.nextDouble(), side = Math.toRadians(-30 + 60 * r.nextDouble());
            double tx = cellX + far * Math.cos(side), ty = cellY + far * Math.sin(side);
            s.drive(Math.min(64, tx), ty, Math.atan2(cellY - ty, cellX - tx) + Math.toRadians(2 * r.nextGaussian()), 45, 0.3);
            e[k] = s.wrong(cellX, cellY);
        }
        return e;
    }

    /** {middle, 95 % and worst} of the distance's error, then of the direction's, over so many matches. */
    static double[] all(int matches, boolean camera) {
        double[] in = new double[6 * matches], deg = new double[6 * matches];
        for (int m = 0; m < matches; m++) {
            double[][] e = match(m, camera);
            for (int k = 0; k < 6; k++) { in[6 * m + k] = Math.abs(e[k][0]); deg[6 * m + k] = Math.abs(e[k][1]); }
        }
        Arrays.sort(in);
        Arrays.sort(deg);
        int n = in.length;
        return new double[]{in[n / 2], in[n * 95 / 100], in[n - 1], deg[n / 2], deg[n * 95 / 100], deg[n - 1]};
    }

    /**
     * The same robot is put down many times, never quite right: up to gap in off the wall, sideways +-4 in, crooked +-4 deg, and its camera
     * stands there for so long (s). @return how wrong it is each time {off the wall (in), sideways (in), heading (deg)}
     */
    static double[][] starts(long seed, int times, double gap, double badShare, double seconds) {
        FieldFix.forgetLearned();
        CameraSim robot = new CameraSim(seed);
        Random r = new Random(seed * 17 + 3);
        double[][] e = new double[times][];
        for (int k = 0; k < times; k++) {
            CameraSim s = new CameraSim(seed * 1000 + k);
            s.pitchOff = robot.pitchOff; s.scale = robot.scale; s.yawOff = robot.yawOff;
            s.badShare = badShare;
            s.x -= gap * r.nextDouble();
            s.y += 8 * (r.nextDouble() - 0.5);
            s.h += Math.toRadians(8 * (r.nextDouble() - 0.5));
            for (double t = 0; t < seconds; t += DT) s.step(0, 0, 0);
            double[] p = s.pose();
            e[k] = new double[]{Math.abs(p[0] - s.x), Math.abs(p[1] - s.y), Math.abs(Math.toDegrees(Math.IEEEremainder(p[2] - s.h, 2 * Math.PI)))};
        }
        return e;
    }

    /** {middle, 95 %, worst} of the start's error off the wall, sideways and in heading; the first INIT left out (nothing learned yet). */
    static double[][] startErrors(int robots, double gap, double badShare, double seconds) {
        double[][] all = new double[3][9 * robots], out = new double[3][];
        for (int m = 0; m < robots; m++) {
            double[][] e = starts(m, 10, gap, badShare, seconds);
            for (int k = 1; k < 10; k++) for (int j = 0; j < 3; j++) all[j][9 * m + k - 1] = e[k][j];
        }
        for (int j = 0; j < 3; j++) {
            Arrays.sort(all[j]);
            out[j] = new double[]{all[j][all[j].length / 2], all[j][all[j].length * 95 / 100], all[j][all[j].length - 1]};
        }
        return out;
    }

    /** Standing in front of the hive for 20 s: how far off do the place (in) and the heading (deg) get, 95 % and worst. */
    static double[] standing(int robots, double badShare) {
        double[] in = new double[robots * 900], deg = new double[robots * 900];
        for (int m = 0; m < robots; m++) {
            FieldFix.forgetLearned();
            CameraSim s = new CameraSim(m);
            for (int i = 0; i < 70; i++) s.step(0, 0, 0);                    // INIT at the wall, all in order
            s.badShare = badShare;
            s.drive(55, -20, Math.PI - 0.15, 45, 0);
            for (int i = 0; i < 900; i++) {
                s.step(0, 0, 0);
                double[] p = s.pose();
                in[900 * m + i] = Math.hypot(p[0] - s.x, p[1] - s.y);
                deg[900 * m + i] = Math.abs(Math.toDegrees(Math.IEEEremainder(p[2] - s.h, 2 * Math.PI)));
            }
        }
        Arrays.sort(in);
        Arrays.sort(deg);
        int n = in.length;
        return new double[]{in[n * 95 / 100], in[n - 1], deg[n * 95 / 100], deg[n - 1]};
    }

    /** The table for "trust the camera" (24 Dec 2026). */
    static void trust(int n) {
        for (double[] c : new double[][]{{0, 0, 1.5}, {4, 0, 1.5}, {4, 0.2, 1.5}, {4, 0, 15}}) {
            double[][] e = startErrors(n, c[0], c[1], c[2]);
            System.out.println(String.format(Locale.US, "start: up to %.0f in off the wall, %2.0f %% bad, after %4.1f s: off the wall %.2f / %.2f / %.2f in | sideways %.2f / %.2f / %.2f in | heading %.1f / %.1f / %.1f deg (middle / 95 %% / worst)",
                    c[0], 100 * c[1], c[2], e[0][0], e[0][1], e[0][2], e[1][0], e[1][1], e[1][2], e[2][0], e[2][1], e[2][2]));
        }
        for (double bad : new double[]{0, 0.2, 0.5}) {
            double[] e = standing(n, bad);
            System.out.println(String.format(Locale.US, "standing 19 s, %2.0f %% bad pictures: place 95 %% %.2f, worst %.2f in | heading 95 %% %.1f, worst %.1f deg", 100 * bad, e[0], e[1], e[2], e[3]));
        }
    }

    public static void main(String[] args) {
        int n = args.length > 0 ? Integer.parseInt(args[0]) : 300;
        if (args.length > 1) {
            for (int i = 2; i + 1 < args.length; i += 2) {
                try {
                    java.lang.reflect.Field f = RobotConstants.class.getField(args[i]);
                    f.setDouble(null, Double.parseDouble(args[i + 1]));
                } catch (ReflectiveOperationException e) {
                    throw new IllegalArgumentException(args[i]);
                }
            }
            trust(n);
            print("6 shots a match, with camera", all(n, true));
            return;
        }
        System.out.println("                           distance: middle  95%   worst (in) | direction: middle  95%  worst (deg)");
        print("without the camera", all(n, false));
        double g0 = RobotConstants.LL_GAIN, h0 = RobotConstants.LL_HEADING_GAIN;
        for (double g : new double[]{0.02, 0.05, 0.1, 0.2, 0.4}) {
            RobotConstants.LL_GAIN = g;
            print("LL_GAIN " + g, all(n, true));
        }
        RobotConstants.LL_GAIN = g0;
        for (double g : new double[]{0, 0.003, 0.01, 0.03, 0.1}) {
            RobotConstants.LL_HEADING_GAIN = g;
            print("LL_HEADING_GAIN " + g, all(n, true));
        }
        RobotConstants.LL_HEADING_GAIN = h0;
    }

    private static void print(String what, double[] e) {
        System.out.println(String.format(Locale.US, "%-32s %8.2f %7.2f %7.2f        | %10.2f %7.2f %6.2f", what, e[0], e[1], e[2], e[3], e[4], e[5]));
    }
}
